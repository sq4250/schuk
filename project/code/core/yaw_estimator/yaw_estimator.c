#include "yaw_estimator.h"
#include "utils/phys_const.h"
#include <math.h>

#define YAW_Q       0.0001f
#define YAW_R       0.01f
#define YAW_P_MIN   1e-4f
#define YAW_K_MIN   0.20f

static float yaw_est_world;
static float yaw_ekf_prev;
static float yaw_obs_last_world;
static float P;
static bool ready;

/* ── 四元数 → 欧拉角 (仅本文件使用) ── */
static void quat_to_euler(float rpy[3], const quat_t *q) {
    float w = q->w, x = q->x, y = q->y, z = q->z;
    rpy[0] = atan2f(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y));
    rpy[1] = asinf(2.0f * (x * z + w * y));
    rpy[2] = atan2f(2.0f * (w * z - x * y), 1.0f - 2.0f * (y * y + z * z));
}

static float wrap_pi(float a) {
    while (a >  PI_F) a -= 2.0f * PI_F;
    while (a < -PI_F) a += 2.0f * PI_F;
    return a;
}

void yaw_est_init(void) {
    yaw_est_world = 0.0f;
    yaw_ekf_prev  = 0.0f;
    P             = 0.1f;
    ready         = false;
}

void yaw_est_update(const nav_state_t *ns) {
    float rpy[3];
    quat_to_euler(rpy, &ns->q);
    float yaw_ekf = rpy[2];

    if (!ready) {
        yaw_est_world = yaw_ekf;
        yaw_ekf_prev  = yaw_ekf;
        ready = true;
        return;
    }

    float dyaw = wrap_pi(yaw_ekf - yaw_ekf_prev);
    yaw_est_world = wrap_pi(yaw_est_world + dyaw);
    yaw_ekf_prev  = yaw_ekf;

    P += YAW_Q * LOOP_DT_1KHZ;
    if (P < YAW_P_MIN) P = YAW_P_MIN;
}

void yaw_est_correct(float yaw_obs) {
    if (!ready) return;

    yaw_obs_last_world = yaw_obs;

    float y = wrap_pi(yaw_obs - yaw_est_world);
    float K = P / (P + YAW_R);
    if (K < YAW_K_MIN) K = YAW_K_MIN;

    yaw_est_world = wrap_pi(yaw_est_world + K * y);
    P = (1.0f - K) * P;
    if (P < YAW_P_MIN) P = YAW_P_MIN;
}

float yaw_est_get(void)      { return yaw_est_world; }
float yaw_est_last_obs(void) { return yaw_obs_last_world; }
