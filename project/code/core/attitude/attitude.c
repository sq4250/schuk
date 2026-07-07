#include "attitude.h"
#include "zf_driver_delay.h"
#include "core/attitude/ekf.h"
#include "utils/phys_const.h"
#include <math.h>
#include <string.h>

static attitude_t s_att;
static ekf_t      s_ekf;
static uint8      s_hw_quat;

static void q2e(const float *q, float *r, float *p, float *y)
{
    float q0 = q[0], q1 = q[1], q2 = q[2], q3 = q[3];
    *r = atan2f(q0*q1 + q2*q3, 0.5f - q1*q1 - q2*q2);
    float sp = 2.0f * (q0*q2 - q1*q3);
    if (sp >  1.0f) sp =  1.0f;
    if (sp < -1.0f) sp = -1.0f;
    *p = asinf(sp);   /* NWU: nose up = + */
    *y = atan2f(q1*q2 + q0*q3, 0.5f - q2*q2 - q3*q3);
}

attitude_t *attitude_get(void)
{
    return &s_att;
}

void attitude_init(void)
{
    s_att.q[0] = 1.0f;
    s_hw_quat = hal_imu_has_quat();
    if (s_hw_quat) return;

    /* 静止采零偏 + 首帧加速度 → 初始姿态 */
    imu_data_t imu = {0};
    float sum_gx = 0, sum_gy = 0, sum_gz = 0;
    int   n = 0;
    for (int i = 0; i < 100; i++) {
        imu = hal_imu_read();
        if (imu.ok) {
            sum_gx += imu.gyro_x; sum_gy += imu.gyro_y; sum_gz += imu.gyro_z;
            n++;
        }
        system_delay_ms(5);
    }
    if (imu.ok) {
        float ax = imu.accel_x, ay = imu.accel_y, az = imu.accel_z;
        float r = atan2f(-ay, az), p = atan2f(ax, sqrtf(ay*ay + az*az));
        float cr = cosf(0.5f*r), sr = sinf(0.5f*r);
        float cp = cosf(0.5f*p), sp = sinf(0.5f*p);
        s_att.q[0] = cr*cp; s_att.q[1] = sr*cp;
        s_att.q[2] = cr*sp; s_att.q[3] = -sr*sp;
    }

    /* q_noise:   极小 → 姿态几乎纯靠陀螺积分, 加速度计只做缓慢修正 */
    /* a_noise:   极大 → 加速度残差几乎全部被 a_ext 吸收 */
    /* a_beta:    衰减率, 越大 a_ext 归零越快 */
    ekf_init(&s_ekf, 0.001f,    /* dt */
            0.5f, 20.0f,        /* q_noise, bias_noise */
            100.0f,              /* acc_r: 量测噪声 (m/s²)² */
            10000.0f,            /* a_noise: 外部加速度过程噪声 (极限) */
            10.0f);              /* a_beta: 衰减率, τ=100ms */

    memcpy(s_ekf.q, s_att.q, sizeof(s_att.q));
    if (n > 0) {
        s_ekf.bias[0] = sum_gx / (float)n;
        s_ekf.bias[1] = sum_gy / (float)n;
        s_ekf.bias[2] = sum_gz / (float)n;
    }
}

void attitude_update(const imu_data_t *imu)
{
    if (s_hw_quat) {
        quat_t q;
        if (hal_imu_read_quat(&q)) {
            s_att.q[0] = q.w; s_att.q[1] = q.x;
            s_att.q[2] = q.y; s_att.q[3] = q.z;
        }
    } else if (imu && imu->ok) {
        ekf_update(&s_ekf,
                   imu->gyro_x, imu->gyro_y, imu->gyro_z,   /* rad/s */
                   imu->accel_x * GRAVITY_MSS,
                   imu->accel_y * GRAVITY_MSS,
                   imu->accel_z * GRAVITY_MSS);
        s_att.q[0] = s_ekf.q[0]; s_att.q[1] = s_ekf.q[1];
        s_att.q[2] = s_ekf.q[2]; s_att.q[3] = s_ekf.q[3];
    }

    q2e(s_att.q, &s_att.roll, &s_att.pitch, &s_att.yaw);
}

void attitude_a_ext(float *ax, float *ay)
{
    *ax = s_ekf.a_ext[0];
    *ay = s_ekf.a_ext[1];
}
