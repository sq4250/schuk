#include "attitude.h"
#include "zf_driver_delay.h"
#include "core/attitude/so3_ekf.h"
#include "utils/phys_const.h"
#include <math.h>
#include <string.h>

static attitude_t s_att;
static so3_ekf_t  s_ekf;
static uint8      s_hw_quat;

/* 四元数 → 欧拉角 */
static void q2e(const float *q, float *r, float *p, float *y)
{
    float q0 = q[0], q1 = q[1], q2 = q[2], q3 = q[3];
    *r = atan2f(q0*q1 + q2*q3, 0.5f - q1*q1 - q2*q2) * RAD_TO_DEG_F;
    float sp = 2.0f * (q0*q2 - q1*q3);
    if (sp >  1.0f) sp =  1.0f;
    if (sp < -1.0f) sp = -1.0f;
    *p = asinf(sp) * RAD_TO_DEG_F;
    *y = atan2f(q1*q2 + q0*q3, 0.5f - q2*q2 - q3*q3) * RAD_TO_DEG_F;
}

/* 四元数 → 旋转矩阵 (body→world) */
static void quat_to_rot(const float q[4], float R[9])
{
    float w = q[0], x = q[1], y = q[2], z = q[3];
    float xx = x*x, yy = y*y, zz = z*z;
    float wx = w*x, wy = w*y, wz = w*z;
    float xy = x*y, xz = x*z, yz = y*z;

    R[0] = 1.0f - 2.0f*(yy + zz);
    R[1] = 2.0f*(xy - wz);
    R[2] = 2.0f*(xz + wy);
    R[3] = 2.0f*(xy + wz);
    R[4] = 1.0f - 2.0f*(xx + zz);
    R[5] = 2.0f*(yz - wx);
    R[6] = 2.0f*(xz - wy);
    R[7] = 2.0f*(yz + wx);
    R[8] = 1.0f - 2.0f*(xx + yy);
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

    so3_ekf_init(&s_ekf, 0.001f,    /* dt */
                 1.0f, 20.0f,        /* q_noise, bias_noise */
                 100.0f);            /* acc_r */

    /* 初始旋转矩阵 */
    quat_to_rot(s_att.q, s_ekf.R);

    if (n > 0) {
        /* gyro 现在是 deg/s, EKF 需要 rad/s */
        s_ekf.bias[0] = (sum_gx / (float)n) * DEG_TO_RAD_F;
        s_ekf.bias[1] = (sum_gy / (float)n) * DEG_TO_RAD_F;
        s_ekf.bias[2] = (sum_gz / (float)n) * DEG_TO_RAD_F;
    }
}

/* R → 四元数 (与 so3_ekf.c 中保持一致) */
static void rot_to_quat(const float R[9], float q[4])
{
    float t = R[0] + R[4] + R[8];

    if (t > 0.0f) {
        float s = sqrtf(t + 1.0f) * 2.0f;
        q[0] = 0.25f * s;
        q[1] = (R[7] - R[5]) / s;
        q[2] = (R[2] - R[6]) / s;
        q[3] = (R[3] - R[1]) / s;
    } else if (R[0] > R[4] && R[0] > R[8]) {
        float s = sqrtf(1.0f + R[0] - R[4] - R[8]) * 2.0f;
        q[0] = (R[7] - R[5]) / s;
        q[1] = 0.25f * s;
        q[2] = (R[1] + R[3]) / s;
        q[3] = (R[2] + R[6]) / s;
    } else if (R[4] > R[8]) {
        float s = sqrtf(1.0f + R[4] - R[0] - R[8]) * 2.0f;
        q[0] = (R[2] - R[6]) / s;
        q[1] = (R[1] + R[3]) / s;
        q[2] = 0.25f * s;
        q[3] = (R[5] + R[7]) / s;
    } else {
        float s = sqrtf(1.0f + R[8] - R[0] - R[4]) * 2.0f;
        q[0] = (R[3] - R[1]) / s;
        q[1] = (R[2] + R[6]) / s;
        q[2] = (R[5] + R[7]) / s;
        q[3] = 0.25f * s;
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
        so3_ekf_update(&s_ekf,
                       imu->gyro_x * DEG_TO_RAD_F,    /* deg/s → rad/s */
                       imu->gyro_y * DEG_TO_RAD_F,
                       imu->gyro_z * DEG_TO_RAD_F,
                       imu->accel_x * GRAVITY_MSS,
                       imu->accel_y * GRAVITY_MSS,
                       imu->accel_z * GRAVITY_MSS);

        /* R → 四元数 (保持对外接口不变) */
        rot_to_quat(s_ekf.R, s_att.q);
    }

    q2e(s_att.q, &s_att.roll, &s_att.pitch, &s_att.yaw);
}

void attitude_get_acc(float *ax, float *ay)
{
    *ax = s_ekf.a_ext[0];
    *ay = s_ekf.a_ext[1];
}
