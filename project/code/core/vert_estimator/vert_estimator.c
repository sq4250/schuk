#include "vert_estimator.h"
#include "core/attitude/attitude.h"
#include "hal/tof/hal_tof.h"
#include "utils/phys_const.h"
#include <math.h>
#include <string.h>

#define ZVEL_OFFSET_X           50.0f
#define ZVEL_OFFSET_Y           0.0f
#define ZVEL_OFFSET_Z           0.0f
#define ZVEL_NOISE_VEL          0.01f
#define ZVEL_NOISE_BIAS         0.001f
#define ZVEL_NOISE_TOF          4.0f
#define ZVEL_INIT_P_POS         100.0f
#define ZVEL_INIT_P_VEL         100.0f
#define ZVEL_INIT_P_BIAS        1.0f
#define ZVEL_ACCEL_SCALE        1000.0f
#define ZVEL_PROCESS_NOISE      0.01f
/* ── 卡方野值剔除 ── */
#define ZVEL_CHI2_99            6.635f   /* χ²(1, p=0.99) */
#define ZVEL_FALLBACK_ALPHA     0.15f    /* 无内点时保守趋近全体均值 */

typedef struct {
    float pos, vel, bias;
    float p[9];
    float nv, nb, nt;
    float ox, oy, oz;
} est_t;

static est_t s;

static void predict(void) {
    imu_data_t  imu = hal_imu_read();
    attitude_t *att = attitude_get();
    float r = att->roll * DEG_TO_RAD_F, p = att->pitch * DEG_TO_RAD_F;
    float cr = cosf(r), sr = sinf(r), cp = cosf(p), sp = sinf(p);

    float dt  = LOOP_DT_1KHZ;
    float dt2 = dt * dt;
    float h   = 0.5f * dt2;

    float az = ((-sp * imu.accel_x + sr * cp * imu.accel_y + cr * cp * imu.accel_z) * ZVEL_ACCEL_SCALE) - s.bias;
    s.pos += s.vel * dt + 0.5f * az * dt2;
    s.vel += az * dt;

    float a0 = s.p[0] + dt * s.p[1] - h * s.p[2];
    float a1 = s.p[1] + dt * s.p[4] - h * s.p[5];
    float a2 = s.p[2] + dt * s.p[5] - h * s.p[8];
    float a4 = s.p[4] - dt * s.p[5];
    float a5 = s.p[5] - dt * s.p[8];

    s.p[0] = a0 + dt * a1 - h * a2 + ZVEL_PROCESS_NOISE * s.nv * dt2 * dt2;
    s.p[1] = a1 - dt * a2;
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
    float r = att->roll * DEG_TO_RAD_F, p = att->pitch * DEG_TO_RAD_F;
    float cr = cosf(r), cp = cosf(p);
    float lever = s.ox * sinf(p) - s.oy * sinf(r) * cp + s.oz * cr * cp;

    /* 一趟扫描: 同时收集全体均值和卡方内点新息 */
    float sum_all = 0.0f;
    uint8 n_all = 0;
    float sum_y_inl = 0.0f;
    uint8 n_inl = 0;
    float S_zone = s.p[0] + s.nt;
    if (S_zone < 1e-4f) S_zone = 1e-4f;

    for (uint8 i = 0; i < TOF_ZONES; i++) {
        if (tof.status[i] != 5U && tof.status[i] != 9U) continue;
        if (tof.dist_mm[i] <= 0) continue;
        float z = (float)tof.dist_mm[i] * 0.1f * cr * cp + lever;
        sum_all += z;
        n_all++;

        float y_i = z - s.pos;
        if (y_i * y_i / S_zone <= ZVEL_CHI2_99) {
            sum_y_inl += y_i;
            n_inl++;
        }
    }
    if (n_all == 0) return;

    float y, K0, K1, K2;

    if (n_inl > 0) {
        y  = sum_y_inl / (float)n_inl;
        K0 = s.p[0] / S_zone;
        K1 = s.p[3] / S_zone;
        K2 = s.p[6] / S_zone;
    } else {
        y  = sum_all / (float)n_all - s.pos;
        K0 = ZVEL_FALLBACK_ALPHA;
        K1 = 0.0f;
        K2 = 0.0f;
    }

    s.pos  += K0 * y;  s.vel  += K1 * y;  s.bias += K2 * y;
    s.p[0] -= K0 * s.p[0];  s.p[1] -= K0 * s.p[1];  s.p[2] -= K0 * s.p[2];
    s.p[3] -= K1 * s.p[0];  s.p[4] -= K1 * s.p[1];  s.p[5] -= K1 * s.p[2];
    s.p[6] -= K2 * s.p[0];  s.p[7] -= K2 * s.p[1];  s.p[8] -= K2 * s.p[2];
}

void vert_estimator_init(float nv, float nb, float nt) {
    memset(&s, 0, sizeof(s));
    s.p[0] = ZVEL_INIT_P_POS; s.p[4] = ZVEL_INIT_P_VEL; s.p[8] = ZVEL_INIT_P_BIAS;
    s.nv = nv; s.nb = nb; s.nt = nt;
    s.ox = ZVEL_OFFSET_X; s.oy = ZVEL_OFFSET_Y; s.oz = ZVEL_OFFSET_Z;
}

void vert_estimator_tick(void) {
    predict();
    update();
}

float vert_estimator_velocity(void) { return s.vel; }
float vert_estimator_position(void) { return s.pos; }
