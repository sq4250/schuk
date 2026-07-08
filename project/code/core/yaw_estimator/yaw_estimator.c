#include "yaw_estimator.h"
#include "utils/phys_const.h"
#include <math.h>

/* ── KF 参数 ── */
#define YAW_Q       0.0001f    /* 过程噪声 (rad²/step), gyro 积分的不确定度 */
#define YAW_R       0.01f      /* 量测噪声 (rad²) */
#define YAW_P_MIN   1e-4f      /* P 下限: 不过度自信 */
#define YAW_P_MAX   1.0f       /* P 上限: 长时间无观测后 K 不超过 ~0.99 */
#define YAW_K_MIN   0.20f      /* K 下限: 每观测至少 20% 权重 */

static float yaw_est_world;
static float yaw_last_obs;
static float s_wz;
static float P;
static bool  ready;
static bool  has_obs;

static float wrap_pi(float a) {
    while (a >  PI_F) a -= 2.0f * PI_F;
    while (a < -PI_F) a += 2.0f * PI_F;
    return a;
}

void yaw_est_init(void) {
    yaw_est_world = 0.0f;
    P             = 0.1f;
    ready         = false;
}

/* ── 预测: body gyro → 世界 Z 角速度 → 积分 ── */
void yaw_est_predict(const float q[4], const float g[3]) {
    float q0 = q[0], q1 = q[1], q2 = q[2], q3 = q[3];

    /* 旋转矩阵最后一行: world Z = R(q) * body */
    float R20 = 2.0f * (q1 * q3 - q0 * q2);
    float R21 = 2.0f * (q2 * q3 + q0 * q1);
    float R22 = 1.0f - 2.0f * (q1 * q1 + q2 * q2);

    /* g[] 是 deg/s, 转为 rad/s */
    float wz = (R20 * g[0] + R21 * g[1] + R22 * g[2]) * DEG_TO_RAD_F;
    s_wz = wz;

    if (!ready) {
        ready = true;
        return;   /* 初始航向 = 0, 等观测修正 */
    }

    yaw_est_world = wrap_pi(yaw_est_world + wz * LOOP_DT_1KHZ);

    P += YAW_Q * LOOP_DT_1KHZ;
    if (P < YAW_P_MIN) P = YAW_P_MIN;
    if (P > YAW_P_MAX) P = YAW_P_MAX;
}

/* ── 修正: 标量 Kalman update ── */
void yaw_est_correct(float yaw_obs) {
    if (!ready) return;

    float y = wrap_pi(yaw_obs - yaw_est_world);
    float K = P / (P + YAW_R);
    if (K < YAW_K_MIN) K = YAW_K_MIN;

    yaw_est_world = wrap_pi(yaw_est_world + K * y);
    P = (1.0f - K) * P;
    if (P < YAW_P_MIN) P = YAW_P_MIN;

    yaw_last_obs = yaw_obs;
    has_obs = true;
}

float yaw_est_get(void)      { return yaw_est_world; }
float yaw_est_last_obs(void) { return yaw_last_obs; }
float yaw_est_wz(void)       { return s_wz; }
uint8 yaw_est_has_obs(void)  { return has_obs; }
