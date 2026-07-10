#include "yaw_estimator.h"
#include "utils/phys_const.h"
#include <math.h>

/* ── 2 态 KF: [yaw(rad), bias(rad/s)] ── */
#define YAW_Q       1e-5f     /* 过程噪声 (rad²/step) */
#define YAW_BIAS_Q  1e-10f    /* 偏置随机游走 (rad²/s² per step) */
#define YAW_R       0.01f     /* 量测噪声 (rad²) */
#define YAW_P0      0.1f      /* 初始 P00 */
#define YAW_P_MIN   1e-4f     /* P00 下限 */
#define YAW_BIAS_MAX 0.05f    /* bias 钳位 ±0.05 rad/s (≈3°/s) */

static float s_yaw, s_bias;
static float s_p00, s_p01, s_p11;
static float s_wz, s_last_obs;
static bool  s_ready, s_has_obs;

static float wrap_pi(float a) {
    while (a >  PI_F) a -= 2.0f * PI_F;
    while (a < -PI_F) a += 2.0f * PI_F;
    return a;
}

void yaw_est_init(void) {
    s_yaw = 0.0f; s_bias = 0.0f;
    s_p00 = YAW_P0; s_p01 = 0.0f; s_p11 = 1e-6f;
    s_ready = false;
}

/* ── 预测: (gyro − bias) → 世界 Z 角速度 → 积分 ── */
void yaw_est_predict(const float q[4], const float g[3]) {
    float q0 = q[0], q1 = q[1], q2 = q[2], q3 = q[3];
    float R20 = 2.0f * (q1 * q3 - q0 * q2);
    float R21 = 2.0f * (q2 * q3 + q0 * q1);
    float R22 = 1.0f - 2.0f * (q1 * q1 + q2 * q2);

    float wz = (R20 * g[0] + R21 * g[1] + R22 * g[2]) * DEG_TO_RAD_F;
    s_wz = wz;

    if (!s_ready) { s_ready = true; return; }

    float dt = LOOP_DT_1KHZ;
    s_yaw = wrap_pi(s_yaw + (wz - s_bias) * dt);

    /* P = F·P·F' + Q,  F = [[1,-dt],[0,1]] */
    float dt2 = dt * dt;
    s_p00 += -2.0f * dt * s_p01 + dt2 * s_p11 + YAW_Q;
    s_p01 += -dt * s_p11;
    s_p11 += YAW_BIAS_Q;
    if (s_p00 < YAW_P_MIN) s_p00 = YAW_P_MIN;
    if (s_p11 < 1e-8f)     s_p11 = 1e-8f;
}

/* ── 修正: yaw 观测 → 更新 yaw + bias ── */
void yaw_est_correct(float yaw_obs) {
    if (!s_ready) return;

    float y  = wrap_pi(yaw_obs - s_yaw);
    float S  = s_p00 + YAW_R;
    float K0 = s_p00 / S;
    float K1 = s_p01 / S;

    s_yaw  = wrap_pi(s_yaw  + K0 * y);
    s_bias += K1 * y;

    if      (s_bias >  YAW_BIAS_MAX) s_bias =  YAW_BIAS_MAX;
    else if (s_bias < -YAW_BIAS_MAX) s_bias = -YAW_BIAS_MAX;

    /* P = (I−KH)·P */
    s_p00 -= K0 * s_p00;
    s_p01 -= K0 * s_p01;
    s_p11 -= K1 * s_p01;
    if (s_p00 < YAW_P_MIN) s_p00 = YAW_P_MIN;

    s_last_obs = yaw_obs;
    s_has_obs = true;
}

float yaw_est_get(void)      { return s_yaw; }
float yaw_est_bias(void)     { return s_bias; }
float yaw_est_last_obs(void) { return s_last_obs; }
float yaw_est_wz(void)       { return s_wz; }
uint8 yaw_est_has_obs(void)  { return s_has_obs; }
