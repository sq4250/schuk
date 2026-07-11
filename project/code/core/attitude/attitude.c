#include "attitude.h"
#include "zf_driver_delay.h"
#include "core/iekf/iekf.h"
#include "utils/phys_const.h"
#include <math.h>
#include <string.h>

static attitude_t s_att;
static iekf_t     s_iekf;
static uint8      s_hw_quat;
static float      s_gbias[3];     /* 静止校准的陀螺零偏 (rad/s) */
static float      s_acc_scale;    /* 加速度计放缩系数: |a_raw * scale| = 1g */

iekf_t *attitude_get_iekf(void) { return &s_iekf; }

attitude_t *attitude_get(void)          { return &s_att; }
float       attitude_get_acc_scale(void) { return s_acc_scale; }

/* quat → 欧拉角 */
static void q2e(const float *q, float *r, float *p, float *y)
{
    float q0 = q[0], q1 = q[1], q2 = q[2], q3 = q[3];
    *r = atan2f(q0*q1 + q2*q3, 0.5f - q1*q1 - q2*q2);
    float sp = 2.0f * (q0*q2 - q1*q3);
    if (sp >  1.0f) sp =  1.0f;
    if (sp < -1.0f) sp = -1.0f;
    *p = asinf(sp);
    *y = atan2f(q1*q2 + q0*q3, 0.5f - q2*q2 - q3*q3);
}

void attitude_init(void)
{
    s_att.q[0] = 1.0f;
    s_hw_quat  = hal_imu_has_quat();
    s_gbias[0] = 0.0f; s_gbias[1] = 0.0f; s_gbias[2] = 0.0f;

    if (s_hw_quat) return;

    /* 静止采样: 陀螺零偏 + 加速度计放缩 + 初始姿态 */
    imu_data_t imu = {0};
    float sum_gx = 0, sum_gy = 0, sum_gz = 0;
    float sum_ax = 0, sum_ay = 0, sum_az = 0;
    int n = 0;
    for (int i = 0; i < 100; i++) {
        imu = hal_imu_read();
        if (imu.ok) {
            sum_gx += imu.gyro_x; sum_gy += imu.gyro_y; sum_gz += imu.gyro_z;
            sum_ax += imu.accel_x; sum_ay += imu.accel_y; sum_az += imu.accel_z;
            n++;
        }
        system_delay_ms(5);
    }

    float r0 = 0.0f, p0 = 0.0f;
    if (n > 0) {
        /* 加速度计放缩: |avg(a)*scale| = 1g */
        float avg_ax = sum_ax / (float)n;
        float avg_ay = sum_ay / (float)n;
        float avg_az = sum_az / (float)n;
        float avg_norm = sqrtf(avg_ax*avg_ax + avg_ay*avg_ay + avg_az*avg_az);
        if (avg_norm > 0.5f && avg_norm < 1.5f)
            s_acc_scale = 1.0f / avg_norm;

        /* 初始姿态: 平均加速度 → roll/pitch (NWU) */
        r0 = atan2f(-avg_ay, avg_az);
        p0 = atan2f(avg_ax, sqrtf(avg_ay*avg_ay + avg_az*avg_az));

        float cr = cosf(0.5f*r0), sr = sinf(0.5f*r0);
        float cp = cosf(0.5f*p0), sp = sinf(0.5f*p0);
        s_att.q[0] = cr*cp; s_att.q[1] = sr*cp;
        s_att.q[2] = cr*sp; s_att.q[3] = -sr*sp;

        /* 陀螺零偏 */
        s_gbias[0] = sum_gx / (float)n;
        s_gbias[1] = sum_gy / (float)n;
        s_gbias[2] = sum_gz / (float)n;
    }

    /* IEKF 初始化: roll, pitch 从 acc 粗对准, P0_z 来自 config */
    iekf_init(&s_iekf, 0.001f,
              IEKF_Q_GYRO, IEKF_Q_ACC,
              r0, p0,
              100.0f);   /* 初始高度=100cm (1m) */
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
        /* 去零偏 + 加速度计放缩 */
        float gx = imu->gyro_x - s_gbias[0];
        float gy = imu->gyro_y - s_gbias[1];
        float gz = imu->gyro_z - s_gbias[2];

        ie_kf_predict(&s_iekf, gx, gy, gz,
                      imu->accel_x * s_acc_scale,
                      imu->accel_y * s_acc_scale,
                      imu->accel_z * s_acc_scale);

        /* R → 四元数 + 欧拉角 */
        iekf_rot_to_quat(s_iekf.x.R, s_att.q);
    }

    q2e(s_att.q, &s_att.roll, &s_att.pitch, &s_att.yaw);
}
