#include "yaw.h"
#include "attitude.h"
#include "utils/phys_const.h"
#include <math.h>

/* ═══════════════════════════════════════════════════════════════
 *  yaw — 2 态 Kalman [yaw_rad, bias_rad_s]
 *
 *  预测: (gyro_world_z − bias) * dt → 积分
 *  修正: 视觉 V 标观测
 * ═══════════════════════════════════════════════════════════════ */

#define YAW_Q         1e-5f     /* 过程噪声 (rad²/step)        */
#define YAW_BIAS_Q    1e-10f    /* 偏置随机游走 (rad²/s²/step) */
#define YAW_R         0.01f     /* 量测噪声 (rad²)             */
#define YAW_P0        0.1f      /* 初始 P00                    */
#define YAW_P_MIN     1e-4f     /* P00 下限                    */
#define YAW_BIAS_MAX  0.05f     /* bias 钳位 ±0.05 rad/s (≈3°/s) */

static float s_yaw, s_bias;
static float s_p00, s_p01, s_p11;
static bool  s_ready;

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

void yaw_est_predict(const imu_data_t *imu) {
    attitude_t *att = attitude_get();

    /* body gyro → world Z (rad/s) */
    float q0 = att->q[0], q1 = att->q[1], q2 = att->q[2], q3 = att->q[3];
    float R20 = 2.0f * (q1 * q3 - q0 * q2);
    float R21 = 2.0f * (q2 * q3 + q0 * q1);
    float R22 = 1.0f - 2.0f * (q1 * q1 + q2 * q2);

    float wz = (R20 * imu->gyro_x + R21 * imu->gyro_y + R22 * imu->gyro_z) * DEG_TO_RAD_F;

    if (!s_ready) { s_ready = true; return; }

    float dt = LOOP_DT_1KHZ;
    s_yaw = wrap_pi(s_yaw + (wz - s_bias) * dt);

    /* P = F·P·F' + Q,  F = [[1, -dt], [0, 1]] */
    float dt2 = dt * dt;
    s_p00 += -2.0f * dt * s_p01 + dt2 * s_p11 + YAW_Q;
    s_p01 += -dt * s_p11;
    s_p11 += YAW_BIAS_Q;
    if (s_p00 < YAW_P_MIN) s_p00 = YAW_P_MIN;
    if (s_p11 < 1e-8f)     s_p11 = 1e-8f;

    /* 同步到 attitude_t */
    att->yaw_rad = s_yaw;
}

void yaw_est_correct(float yaw_obs_rad) {
    if (!s_ready) return;

    float y  = wrap_pi(yaw_obs_rad - s_yaw);
    float S  = s_p00 + YAW_R;
    float K0 = s_p00 / S;
    float K1 = s_p01 / S;

    s_yaw  = wrap_pi(s_yaw  + K0 * y);
    s_bias += K1 * y;

    if      (s_bias >  YAW_BIAS_MAX) s_bias =  YAW_BIAS_MAX;
    else if (s_bias < -YAW_BIAS_MAX) s_bias = -YAW_BIAS_MAX;

    s_p00 -= K0 * s_p00;
    s_p01 -= K0 * s_p01;
    s_p11 -= K1 * s_p01;
    if (s_p00 < YAW_P_MIN) s_p00 = YAW_P_MIN;

    attitude_get()->yaw_rad = s_yaw;
}

float yaw_est_get(void) { return s_yaw; }
