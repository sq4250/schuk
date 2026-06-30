#include "vert_estimator.h"
#include "core/attitude/attitude.h"
#include "hal/tof/hal_tof.h"
#include "utils/phys_const.h"
#include <math.h>
#include <string.h>

#define ZVEL_NOISE_VEL          200.0f    /* q_c: ~1.5Hz, 跟踪vs平滑折中 */
#define ZVEL_NOISE_BIAS         0.01f     /* q_b: τ_bias≈6s */
#define ZVEL_NOISE_TOF          4.0f      /* r: 单区σ≈2cm → 方差4cm² */
#define ZVEL_INIT_P_POS         100.0f    /* σ_pos=10cm */
#define ZVEL_INIT_P_VEL         100.0f    /* σ_vel=10cm/s */
#define ZVEL_INIT_P_BIAS        1.0f      /* σ_bias=1g, 已减重力 */
#define ZVEL_ACCEL_SCALE        1000.0f
#define ZVEL_GRAVITY_SCALED     (1.0f * ZVEL_ACCEL_SCALE)

typedef struct {
    float pos, vel, bias;
    float p[9];
    float nv, nb, nt;
} est_t;

static est_t s;
static float s_tof_raw_cm;
static uint8 s_tof_n_valid;

static void predict(void) {
    imu_data_t  imu = hal_imu_read();
    attitude_t *att = attitude_get();
    float q0 = att->q[0], q1 = att->q[1], q2 = att->q[2], q3 = att->q[3];

    float dt  = LOOP_DT_1KHZ;
    float dt2 = dt * dt;
    float h   = 0.5f * dt2;

    /* R_body→world row3 (Z) from quaternion: 避开 Euler 角符号陷阱 */
    float R20 = 2.0f * (q1 * q3 - q0 * q2);
    float R21 = 2.0f * (q2 * q3 + q0 * q1);
    float R22 = 1.0f - 2.0f * (q1 * q1 + q2 * q2);

    float f_z = R20 * imu.accel_x + R21 * imu.accel_y + R22 * imu.accel_z;
    float az  = f_z * ZVEL_ACCEL_SCALE - ZVEL_GRAVITY_SCALED - s.bias;
    s.pos += s.vel * dt + 0.5f * az * dt2;
    s.vel += az * dt;

    float a0 = s.p[0] + dt * s.p[1] - h * s.p[2];
    float a1 = s.p[1] + dt * s.p[4] - h * s.p[5];
    float a2 = s.p[2] + dt * s.p[5] - h * s.p[8];
    float a4 = s.p[4] - dt * s.p[5];
    float a5 = s.p[5] - dt * s.p[8];

    s.p[0] = a0 + dt * a1 - h * a2 + s.nv * dt2 * dt * 0.33333334f;
    s.p[1] = a1 - dt * a2 + s.nv * dt2 * 0.5f;
    s.p[2] = a2;
    s.p[3] = s.p[1];
    s.p[4] = a4 - dt * a5 + s.nv * dt;
    s.p[5] = a5;
    s.p[6] = s.p[2];
    s.p[7] = s.p[5];
    s.p[8] += s.nb * dt;
}

static void update(void) {
    tof_data_t tof;
    hal_tof_read(&tof);
    if (!tof.fresh) return;

    attitude_t *att = attitude_get();
    float q0 = att->q[0], q1 = att->q[1], q2 = att->q[2], q3 = att->q[3];

    /* R_body→world: TOF 光束 = body -Z, 世界Z投影 = |1-2(q1²+q2²)| */
    float R22 = 1.0f - 2.0f * (q1 * q1 + q2 * q2);
    float proj = R22 > 0.0f ? R22 : -R22;

    /* 收集有效 zone, 算均值 */
    float sum_raw = 0.0f, sum_z = 0.0f;
    uint8 n = 0;

    for (uint8 i = 0; i < TOF_ZONES; i++) {
        if (tof.status[i] != 5U && tof.status[i] != 9U) continue;
        if (tof.dist_mm[i] <= 0) continue;
        sum_raw += (float)tof.dist_mm[i] * 0.1f;
        sum_z   += (float)tof.dist_mm[i] * 0.1f * proj;
        n++;
    }
    if (n == 0) return;

    s_tof_raw_cm  = sum_raw / (float)n;
    s_tof_n_valid = n;

    /* 单点 Kalman 更新: 限制有效测量噪声 ≥ r/4, 防过增益振荡 */
    float r_eff = s.nt / (float)n;
    if (r_eff < s.nt * 0.25f) r_eff = s.nt * 0.25f;
    float z   = sum_z / (float)n;
    float y   = z - s.pos;
    float S   = s.p[0] + r_eff;
    float inv_S = 1.0f / S;
    float K0  = s.p[0] * inv_S;
    float K1  = s.p[3] * inv_S;
    float K2  = s.p[6] * inv_S;

    s.pos  += K0 * y;  s.vel  += K1 * y;  s.bias += K2 * y;
    s.p[0] -= K0 * s.p[0];  s.p[1] -= K0 * s.p[1];  s.p[2] -= K0 * s.p[2];
    s.p[3] -= K1 * s.p[0];  s.p[4] -= K1 * s.p[1];  s.p[5] -= K1 * s.p[2];
    s.p[6] -= K2 * s.p[0];  s.p[7] -= K2 * s.p[1];  s.p[8] -= K2 * s.p[2];
}

void vert_estimator_init(float nv, float nb, float nt) {
    memset(&s, 0, sizeof(s));
    s.p[0] = ZVEL_INIT_P_POS; s.p[4] = ZVEL_INIT_P_VEL; s.p[8] = ZVEL_INIT_P_BIAS;
    s.nv = nv; s.nb = nb; s.nt = nt;
}

void vert_estimator_tick(void) {
    predict();
    update();
}

float vert_estimator_velocity(void)  { return s.vel; }
float vert_estimator_position(void)  { return s.pos; }
float vert_estimator_bias(void)       { return s.bias; }
float vert_estimator_tof_raw_cm(void) { return s_tof_raw_cm; }
uint8 vert_estimator_tof_n_inl(void)  { return s_tof_n_valid; }
