#include "attitude.h"
#include "config.h"
#include "zf_driver_delay.h"
#include "core/attitude/ekf.h"
#include "core/filter/filter.h"
#include "utils/phys_const.h"
#include <math.h>
#include <string.h>

static attitude_t s_att;
static ekf_t      s_ekf;
static bw2_t      s_bw2_gx, s_bw2_gy, s_bw2_gz;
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

    /* 首帧加速度 → 初始姿态 (roll/pitch) */
    imu_data_t imu = {0};
    for (int i = 0; i < 100; i++) {
        imu = hal_imu_read();
        if (imu.ok) break;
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

    ekf_init(&s_ekf, LOOP_DT_1KHZ, ATT_EKF_Q_NOISE, ATT_EKF_ACC_R);
    bw2_init(&s_bw2_gx, 1000.0f, ATT_EKF_GYRO_BW2_FC);
    bw2_init(&s_bw2_gy, 1000.0f, ATT_EKF_GYRO_BW2_FC);
    bw2_init(&s_bw2_gz, 1000.0f, ATT_EKF_GYRO_BW2_FC);
    memcpy(s_ekf.q, s_att.q, sizeof(s_att.q));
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
        float gx = bw2_calc(&s_bw2_gx, imu->gyro_x);
        float gy = bw2_calc(&s_bw2_gy, imu->gyro_y);
        float gz = bw2_calc(&s_bw2_gz, imu->gyro_z);
        ekf_update(&s_ekf,
                   gx, gy, gz,                               /* rad/s, 滤波后 */
                   imu->accel_x, imu->accel_y, imu->accel_z); /* g, 方向only */
        s_att.q[0] = s_ekf.q[0]; s_att.q[1] = s_ekf.q[1];
        s_att.q[2] = s_ekf.q[2]; s_att.q[3] = s_ekf.q[3];
    }

    q2e(s_att.q, &s_att.roll, &s_att.pitch, &s_att.yaw);
}
