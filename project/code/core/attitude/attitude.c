#include "attitude.h"
#include "hal/imu/hal_imu.h"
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
    *r = RAD_TO_DEG_F * atan2f(q0*q1 + q2*q3, 0.5f - q1*q1 - q2*q2);
    *p = RAD_TO_DEG_F * asinf(-2.0f * (q1*q3 - q0*q2));
    *y = RAD_TO_DEG_F * atan2f(q1*q2 + q0*q3, 0.5f - q2*q2 - q3*q3);
}

attitude_t *attitude_get(void)
{
    return &s_att;
}

void attitude_init(void)
{
    memset(&s_att, 0, sizeof(s_att));
    s_att.q[0] = 1.0f;
    s_hw_quat = hal_imu_has_quat();
    if (!s_hw_quat) {
        ekf_init(&s_ekf, 0.001f, 5.0f, 20.0f, 100.0f);
    }
}

void attitude_update(void)
{
    if (s_hw_quat) {
        quat_t q;
        if (hal_imu_read_quat(&q)) {
            s_att.q[0] = q.w; s_att.q[1] = q.x;
            s_att.q[2] = q.y; s_att.q[3] = q.z;
        }
    } else {
        imu_data_t imu = hal_imu_read();
        if (imu.ok) {
            ekf_update(&s_ekf,
                       imu.gyro_x, imu.gyro_y, imu.gyro_z,
                       imu.accel_x, imu.accel_y, imu.accel_z);
            s_att.q[0] = s_ekf.q[0]; s_att.q[1] = s_ekf.q[1];
            s_att.q[2] = s_ekf.q[2]; s_att.q[3] = s_ekf.q[3];
        }
    }

    q2e(s_att.q, &s_att.roll, &s_att.pitch, &s_att.yaw);
}
