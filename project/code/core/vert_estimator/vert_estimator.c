#include "vert_estimator.h"
#include "core/attitude/attitude.h"
#include "core/filter/filter.h"
#include "hal/tof/hal_tof.h"
#include "utils/phys_const.h"
#include <string.h>

/*
 * 3 状态垂直 KF: [高度(cm), 速度(cm/s), 比力偏置(cm/s²)]
 *··
 * 偏置状态估计 IMU 比力的常值误差, 消除"总是向下"的单向预测偏置.
 * 每 zone 对预测做 χ² 新息检验剔除野值.
 */

#define KF_Q_ACCEL   400.0f    /* 加速度过程噪声 (cm²/s³) */
#define KF_Q_BIAS    1.0f      /* 偏置随机游走 (cm²/s⁴) */
#define KF_R_TOF     15.0f      /* 单区 TOF 测量噪声 (cm²) */
#define KF_CHI2_99   6.635f
#define KF_P0_POS    100.0f    /* 初始位置方差 */
#define KF_P0_VEL    100.0f    /* 初始速度方差 */
#define KF_P0_BIAS   100.0f    /* 初始偏置方差 (σ=10cm/s²) */
#define KF_ACCEL_SCALE  (GRAVITY_MSS * 100.0f)   /* g → cm/s² (979.36) */
#define KF_GRAVITY      (GRAVITY_MSS * 100.0f)
#define KF_FZ_LP_FC       50.0f     /* s_f_z_g 低通截止频率 Hz */
typedef struct {
    float pos, vel, bias;
    float p00, p01, p02, p11, p12, p22;  /* 3×3 对称 P */
} kf_t;

static kf_t s;
static float s_tof_raw_cm;
static uint8 s_tof_n_inl;
static float s_f_z_g;
static filter_bw2_t s_fz_lp;

static void predict(float dt, float az_meas) {
    float dt2 = dt * dt;

    /* 真加速度 = 测量比力折算 - 重力 - 偏置估计 */
    float az = az_meas - s.bias;

    s.pos += s.vel * dt + 0.5f * az * dt2;
    s.vel += az * dt;

    /* P 预测: F·P·F' + Q
     * F = [1, dt, -0.5*dt²; 0, 1, -dt; 0, 0, 1]
     * 展开后: */
    float h  = 0.5f * dt2;    /* -0.5*dt² 项的系数 */
    float p00 = s.p00, p01 = s.p01, p02 = s.p02;
    float p11 = s.p11, p12 = s.p12;
    float p22 = s.p22;

    /* F*P: 临时中间值 */
    float a0 = p00 + dt * p01 - h * p02;
    float a1 = p01 + dt * p11 - h * p12;
    float a2 = p02 + dt * p12 - h * p22;
    // float b1 = p01 - dt * p02;
    float b2 = p11 - dt * p12;
    float b3 = p12 - dt * p22;

    /* (F*P)*F' + Q */
    float qv = KF_Q_ACCEL, qb = KF_Q_BIAS;
    s.p00 = a0 + dt * a1 - h * a2 + qv * dt2 * dt * 0.33333334f + qb * dt2 * dt2 * dt * 0.05f;
    s.p01 = a1 - dt * a2 + qv * dt2 * 0.5f + qb * dt2 * dt2 * 0.125f;
    s.p02 = a2 - qb * dt2 * dt * 0.16666667f;
    s.p11 = b2 - dt * b3 + qv * dt + qb * dt2 * dt * 0.33333334f;
    s.p12 = b3 - qb * dt2 * 0.5f;
    s.p22 = s.p22 + qb * dt;
}

static void update(float y, float r_eff) {
    float S  = s.p00 + r_eff;
    float K0 = s.p00 / S;
    float K1 = s.p01 / S;
    float K2 = s.p02 / S;

    s.pos  += K0 * y;
    s.vel  += K1 * y;
    s.bias += K2 * y;

    /* P = (I-KH)P, 用旧值 */
    float p00 = s.p00, p01 = s.p01, p02 = s.p02;
    s.p00 = p00 - K0 * p00;
    s.p01 = p01 - K0 * p01;
    s.p02 = p02 - K0 * p02;
    s.p11 = s.p11 - K1 * p01;
    s.p12 = s.p12 - K1 * p02;
    s.p22 = s.p22 - K2 * p02;

    if (s.p11 < 1e-3f) s.p11 = 1e-3f;
}

void vert_estimator_init(float nv, float nb, float nt) {
    (void)nv; (void)nb; (void)nt;
    memset(&s, 0, sizeof(s));
    s.p00 = KF_P0_POS;
    s.p11 = KF_P0_VEL;
    s.p22 = KF_P0_BIAS;
    filter_bw2_init(&s_fz_lp, 1000.0f, KF_FZ_LP_FC);
}

void vert_estimator_reset(void) {
    memset(&s, 0, sizeof(s));
    s.p00 = KF_P0_POS;
    s.p11 = KF_P0_VEL;
    s.p22 = KF_P0_BIAS;
}

void vert_estimator_tick(const imu_data_t *imu) {
    attitude_t *att = attitude_get();
    float q0 = att->q[0], q1 = att->q[1], q2 = att->q[2], q3 = att->q[3];

    float R20 = 2.0f * (q1 * q3 - q0 * q2);   /* NWU: R_body→world[2][0] */
    float R21 = 2.0f * (q2 * q3 + q0 * q1);
    float R22 = 1.0f - 2.0f * (q1 * q1 + q2 * q2);

    float fz_raw = R20 * imu->accel_x + R21 * imu->accel_y + R22 * imu->accel_z;
    s_f_z_g = filter_bw2_calc(&s_fz_lp, fz_raw);
    predict(LOOP_DT_1KHZ, s_f_z_g * KF_ACCEL_SCALE - KF_GRAVITY);

    /* ── TOF 更新: 每 zone χ² 检验 ── */
    tof_data_t tof;
    hal_tof_read(&tof);
    if (!tof.fresh) return;

    float proj = R22 > 0.0f ? R22 : -R22;
    float S_zone = s.p00 + KF_R_TOF;
    float inv_S_zone = 1.0f / S_zone;

    float sum_raw = 0.0f, sum_y = 0.0f;
    uint8 n_all = 0, n_inl = 0;

    for (uint8 i = 0; i < TOF_ZONES; i++) {
        if (tof.status[i] != 5U && tof.status[i] != 9U) continue;
        if (tof.dist_mm[i] <= 0) continue;

        float rc = (float)tof.dist_mm[i] * 0.1f;
        float zi = rc * proj;
        float yi = zi - s.pos;

        sum_raw += rc;
        n_all++;

        if (yi * yi * inv_S_zone <= KF_CHI2_99) {
            sum_y += yi;
            n_inl++;
        }
    }
    if (n_all == 0) return;

    s_tof_raw_cm = sum_raw / (float)n_all;
    s_tof_n_inl = n_inl;

    if (n_inl > 0) {
        update(sum_y / (float)n_inl, KF_R_TOF / (float)n_inl);
    } else {
        float z_mean = s_tof_raw_cm * proj;
        update(z_mean - s.pos, KF_R_TOF * 100.0f / (float)n_all);
    }
}

float vert_estimator_velocity(void)  { return s.vel; }
float vert_estimator_position(void)  { return s.pos; }
float vert_estimator_bias(void)      { return s.bias; }
float vert_estimator_tof_raw_cm(void) { return s_tof_raw_cm; }
uint8 vert_estimator_tof_n_inl(void)  { return s_tof_n_inl; }
float vert_estimator_f_z_g(void)      { return s_f_z_g; }
