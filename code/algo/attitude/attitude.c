#include "attitude.h"
#include "QuaternionEKF.h"
#include "Madgwick.h"
#include "Mahony.h"
#include "SFLP.h"
#include "device_manager.h"

// 定义共享内存对象
SHARED_MEMORY_DEFINE(euler_angle_t, attitude);

static euler_angle_t g_euler_angle;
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

    // 2. 角度读取 (尚未包含 bias)
    g_euler_angle.roll = current_ops->get_roll();
    g_euler_angle.pitch = current_ops->get_pitch();
    g_euler_angle.yaw = current_ops->get_yaw();

    // 3. 写入共享内存
    shared_attitude_write(&g_euler_angle);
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
