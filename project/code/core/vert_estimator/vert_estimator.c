#include "vert_estimator.h"
#include "core/attitude/attitude.h"
#include "hal/tof/hal_tof.h"
#include "utils/phys_const.h"
#include <math.h>
#include <string.h>

#define ZVEL_OFFSET_X           50.0f
#define ZVEL_OFFSET_Y           0.0f
#define ZVEL_OFFSET_Z           0.0f
#define ZVEL_NOISE_VEL          20000.0f  /* q_c: 5Hz@4inlier, = r_eff·(2π·f)⁴·T */
#define ZVEL_NOISE_BIAS         1e-4f     /* q_b: ω_b³≈q_b/(2r), τ≈27s, 10s积分离度15.7m */
#define ZVEL_NOISE_TOF          4.0f      /* r: 单区σ≈2cm → 方差4cm² */
#define ZVEL_INIT_P_POS         100.0f    /* σ_pos=10cm, 覆盖静止不确定度 */
#define ZVEL_INIT_P_VEL         100.0f    /* σ_vel=10cm/s */
#define ZVEL_INIT_P_BIAS        1.0f      /* σ_bias=1g, 已减重力, 覆盖传感器偏置 */
#define ZVEL_ACCEL_SCALE        1000.0f
#define ZVEL_GRAVITY_SCALED     (1.0f * ZVEL_ACCEL_SCALE)  /* NWU: 比力Z-1g → 真加速度 */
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

    float f_z = -sp * imu.accel_x + sr * cp * imu.accel_y + cr * cp * imu.accel_z; /* 世界Z比力 (g) */
    float az  = f_z * ZVEL_ACCEL_SCALE - ZVEL_GRAVITY_SCALED - s.bias; /* 真加速度 = 比力 - 重力 */
    s.pos += s.vel * dt + 0.5f * az * dt2;
    s.vel += az * dt;

    float a0 = s.p[0] + dt * s.p[1] - h * s.p[2];
    float a1 = s.p[1] + dt * s.p[4] - h * s.p[5];
    float a2 = s.p[2] + dt * s.p[5] - h * s.p[8];
    float a4 = s.p[4] - dt * s.p[5];
    float a5 = s.p[5] - dt * s.p[8];

    s.p[0] = a0 + dt * a1 - h * a2 + s.nv * dt2 * dt * 0.33333334f;  /* /3→*1/3 */
    s.p[1] = a1 - dt * a2 + s.nv * dt2 * 0.5f;                       /* /2→*0.5 */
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
    float lever = s.ox * sinf(p) - s.oy * sinf(r) * cp + s.oz * cr * cp;  /*  TOF朝下, lever = -(R·offset)_Z */

    /* 一趟扫描: 同时收集全体均值和卡方内点新息 */
    float sum_all = 0.0f;
    uint8 n_all = 0;
    float sum_y_inl = 0.0f;
    uint8 n_inl = 0;
    float S_zone = s.p[0] + s.nt;
    if (S_zone < 1e-4f) S_zone = 1e-4f;
    float inv_S_zone = 1.0f / S_zone;  /* 倒数外提, 循环内 y²*inv 替代 y²/S */

    for (uint8 i = 0; i < TOF_ZONES; i++) {
        if (tof.status[i] != 5U && tof.status[i] != 9U) continue;
        if (tof.dist_mm[i] <= 0) continue;
        float z = (float)tof.dist_mm[i] * 0.1f * cr * cp + lever;  /* TOF朝下, 测量即高度 */
        sum_all += z;
        n_all++;

        float y_i = z - s.pos;
        if (y_i * y_i * inv_S_zone <= ZVEL_CHI2_99) {
            sum_y_inl += y_i;
            n_inl++;
        }
    }
    if (n_all == 0) return;

    float y, K0, K1, K2;

    if (n_inl > 0) {
        float inv_n  = 1.0f / (float)n_inl;     /* 同除数求逆一次 */
        y            = sum_y_inl * inv_n;
        float S_mean = S_zone * inv_n;
        float inv_S  = 1.0f / S_mean;           /* 同除数求逆一次, 三次 Kalman 增益 */
        K0 = s.p[0] * inv_S;
        K1 = s.p[3] * inv_S;
        K2 = s.p[6] * inv_S;
    } else {
        float inv_n = 1.0f / (float)n_all;
        y  = sum_all * inv_n - s.pos;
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
