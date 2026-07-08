#include "mahony.h"
#include "utils/phys_const.h"
#include <math.h>
#include <string.h>

/* ═══════════════════════════════════════════════════════
 *  Mahony 互补滤波器
 *
 *  陀螺积分 + 加速度计修正:
 *    e = acc_meas × acc_pred    (叉积 → 旋转误差)
 *    ω_corr = ω_gyro + Kp·e + Ki·∫e dt
 *    q_dot = 0.5 * q ⊗ [0, ω_corr]
 * ═══════════════════════════════════════════════════════ */

static float s_kp, s_ki;

/* ── 四元数乘法 ── */
static void quat_mul(const float p[4], const float q[4], float out[4])
{
    out[0] = p[0]*q[0] - p[1]*q[1] - p[2]*q[2] - p[3]*q[3];
    out[1] = p[0]*q[1] + p[1]*q[0] + p[2]*q[3] - p[3]*q[2];
    out[2] = p[0]*q[2] - p[1]*q[3] + p[2]*q[0] + p[3]*q[1];
    out[3] = p[0]*q[3] + p[1]*q[2] - p[2]*q[1] + p[3]*q[0];
}

/* ── 归一化 ── */
static void quat_normalize(float q[4])
{
    float n = 1.0f / sqrtf(q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3] + 1e-12f);
    q[0] *= n; q[1] *= n; q[2] *= n; q[3] *= n;
}

/* ── 四元数 → 欧拉角 (deg) ── */
static void q2e(const float q[4], float *r, float *p, float *y)
{
    float q0 = q[0], q1 = q[1], q2 = q[2], q3 = q[3];
    *r = atan2f(q0*q1 + q2*q3, 0.5f - q1*q1 - q2*q2) * RAD_TO_DEG_F;
    float sp = 2.0f * (q0*q2 - q1*q3);
    if (sp >  1.0f) sp =  1.0f;
    if (sp < -1.0f) sp = -1.0f;
    *p = asinf(sp) * RAD_TO_DEG_F;
    *y = atan2f(q1*q2 + q0*q3, 0.5f - q2*q2 - q3*q3) * RAD_TO_DEG_F;
}

void mahony_init(mahony_t *f, float kp, float ki)
{
    memset(f, 0, sizeof(*f));
    f->q[0] = 1.0f;
    s_kp = kp;
    s_ki = ki;
}

void mahony_update(mahony_t *f, float gx, float gy, float gz,
                   float ax, float ay, float az, float dt)
{
    /* ── 归一化加速度计 ── */
    float an = 1.0f / sqrtf(ax*ax + ay*ay + az*az + 1e-12f);
    float axn = ax * an, ayn = ay * an, azn = az * an;

    /* ── 预测重力方向 (q 把 world Z 转到 body) ── */
    float q0 = f->q[0], q1 = f->q[1], q2 = f->q[2], q3 = f->q[3];
    float gx_est = 2.0f * (q1*q3 - q0*q2);
    float gy_est = 2.0f * (q2*q3 + q0*q1);
    float gz_est = 1.0f - 2.0f * (q1*q1 + q2*q2);

    /* ── 叉积 = 旋转误差 ── */
    float ex = ayn * gz_est - azn * gy_est;
    float ey = azn * gx_est - axn * gz_est;
    float ez = axn * gy_est - ayn * gx_est;

    /* ── 振动信任度 ── */
    float dev = fabsf(1.0f / an - 1.0f);
    float trust = 1.0f;
    if (dev > 0.1f) { trust = 0.1f / dev; if (trust < 0.1f) trust = 0.1f; }

    /* ── 积分项 ── */
    float ki_dt = s_ki * dt * trust;
    f->bias_int[0] += ex * ki_dt;
    f->bias_int[1] += ey * ki_dt;
    f->bias_int[2] += ez * ki_dt;

    /* ── 修正角速度 ── */
    float kp = s_kp * trust;
    float cx = gx + kp * ex + f->bias_int[0];
    float cy = gy + kp * ey + f->bias_int[1];
    float cz = gz + kp * ez + f->bias_int[2];

    /* ── 四元数积分: q += 0.5 * q ⊗ [0, ω·dt] ── */
    float dq[4] = { 0, cx * dt, cy * dt, cz * dt };
    float tmp[4];
    quat_mul(f->q, dq, tmp);
    f->q[0] += 0.5f * tmp[0];
    f->q[1] += 0.5f * tmp[1];
    f->q[2] += 0.5f * tmp[2];
    f->q[3] += 0.5f * tmp[3];
    quat_normalize(f->q);

    /* ── 欧拉角 ── */
    q2e(f->q, &f->roll, &f->pitch, &f->yaw);

    /* ── 外部加速度估计 ── */
    float acc_mag = 1.0f / an;
    f->a_ext[0] = (ax - gx_est * acc_mag) * GRAVITY_MSS;
    f->a_ext[1] = (ay - gy_est * acc_mag) * GRAVITY_MSS;

    f->ok = 1;
}
