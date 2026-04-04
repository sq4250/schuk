#include "attitude.h"
#include "QuaternionEKF.h"
#include "Madgwick.h"
#include "Mahony.h"
#include "SFLP.h"
#include "device_manager.h"
#include "phys_const.h"
#include <math.h>

// 定义共享内存对象
SHARED_MEMORY_DEFINE(euler_angle_t, attitude);
SHARED_MEMORY_DEFINE(quaternion_t, attitude_quaternion);

static euler_angle_t g_euler_angle;
static quaternion_t g_quaternion = {1.0f, 0.0f, 0.0f, 0.0f};
static euler_angle_t g_euler_angle_bias = {0.0f, 0.0f, 0.0f};

static const attitude_ops_t *current_ops = NULL;
static imu_data_t cached_imu_data = {0};

// ============================================
// Main Logic
// ============================================

void attitude_init(Attitude_algorithm algo)
{
    device_handle_t *imu_dev = device_get(DEVICE_IMU);
    if (!imu_dev) return;

    // 1. 初始化 IMU 零漂 (SFLP 模式跳过，硬件融合自带漂移补偿)
    if (algo != ATTITUDE_SFLP) {
        imu_init_offset(imu_dev);
    }

    // 2. 绑定算法操作接口
    switch (algo)
    {
    case ATTITUDE_EKF:
        current_ops = EKF_get_ops();
        break;
    case ATTITUDE_MADGWICK:
        current_ops = Madgwick_get_ops();
        break;
    case ATTITUDE_MAHONY:
        current_ops = Mahony_get_ops();
        break;
    case ATTITUDE_SFLP:
        current_ops = SFLP_get_ops();
        break;
    default:
        current_ops = EKF_get_ops();
        break;
    }

    // 3. 执行具体的算法初始化
    if (current_ops && current_ops->init) {
        current_ops->init();
    }
}

void attitude_cal(void)
{
    device_handle_t *imu_dev = device_get(DEVICE_IMU);
    if (!imu_dev || !current_ops) return;

    imu_data_t data = imu_get_data(imu_dev);
    imu_remove_offset(imu_dev, &data);
    cached_imu_data = data;

    // 1. 算法更新
    current_ops->update(data);

    // 2. 四元数读取
    if (current_ops->get_quaternion) {
        current_ops->get_quaternion((float*)&g_quaternion);
    }
    
    // 3. 欧拉角转换 (保持同 EKF 逻辑一致，统一处理)
    float q0 = g_quaternion.q0;
    float q1 = g_quaternion.q1;
    float q2 = g_quaternion.q2;
    float q3 = g_quaternion.q3;

    g_euler_angle.roll  = RAD_TO_DEG_F * atan2f(q0 * q1 + q2 * q3, 0.5f - q1 * q1 - q2 * q2);
    g_euler_angle.pitch = RAD_TO_DEG_F * asinf(-2.0f * (q1 * q3 - q0 * q2));
    g_euler_angle.yaw   = RAD_TO_DEG_F * atan2f(q1 * q2 + q0 * q3, 0.5f - q2 * q2 - q3 * q3);

    // 3. 写入共享内存
    // shared_attitude_write(&g_euler_angle);
    // shared_attitude_quaternion_write(&g_quaternion);
}

const quaternion_t* attitude_get_quaternion(void)
{
    return &g_quaternion;
}

float attitude_get_yaw(void)
{
    return g_euler_angle.yaw - g_euler_angle_bias.yaw;
}

float attitude_get_pitch(void)
{
    return g_euler_angle.pitch - g_euler_angle_bias.pitch;
}

float attitude_get_roll(void)
{
    return g_euler_angle.roll - g_euler_angle_bias.roll;
}

void attitude_set_angle_bias(float roll_bias, float pitch_bias, float yaw_bias)
{
    g_euler_angle_bias.roll = roll_bias;
    g_euler_angle_bias.pitch = pitch_bias;
    g_euler_angle_bias.yaw = yaw_bias;
}

euler_angle_t attitude_get_angle_bias(void)
{
    return g_euler_angle_bias;
}

imu_data_t attitude_get_imu_data(void)
{
    return cached_imu_data;
}
