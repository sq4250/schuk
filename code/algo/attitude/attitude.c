#include "attitude.h"
#include "QuaternionEKF.h"
#include "Madgwick.h"
#include "Mahony.h"
#include "SFLP.h"
#include "device_manager.h"
#include "rte.h"

static euler_angle_t g_euler_angle;
static euler_angle_t g_euler_angle_bias = {0.0f, 0.0f, 0.0f};

static const attitude_ops_t *current_ops = NULL;
static imu_data_t cached_imu_data = {0};
static attitude_sample_t g_remote_sample = {0};
static bool g_remote_sample_valid = false;

// 多核模式标志：如果为true，从RTE读取姿态数据；否则本地计算
static bool multicore_mode = false;

static bool attitude_refresh_remote_sample(void)
{
    rte_attitude_t att;

    if (!multicore_mode)
    {
        return false;
    }

    if (rte_read_attitude(&att))
    {
        g_remote_sample.angle.roll = att.roll;
        g_remote_sample.angle.pitch = att.pitch;
        g_remote_sample.angle.yaw = att.yaw;
        g_remote_sample.imu_data.gyro_x = att.gyro_x;
        g_remote_sample.imu_data.gyro_y = att.gyro_y;
        g_remote_sample.imu_data.gyro_z = att.gyro_z;
        g_remote_sample.imu_data.accel_x = att.accel_x;
        g_remote_sample.imu_data.accel_y = att.accel_y;
        g_remote_sample.imu_data.accel_z = att.accel_z;
        g_remote_sample.timestamp_ms = att.timestamp_ms;
        g_remote_sample_valid = true;
    }

    return g_remote_sample_valid;
}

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
}

float attitude_get_yaw(void)
{
    attitude_sample_t sample;

    if (attitude_get_sample(&sample)) {
        return sample.angle.yaw - g_euler_angle_bias.yaw;
    }
    return g_euler_angle.yaw - g_euler_angle_bias.yaw;
}

float attitude_get_pitch(void)
{
    attitude_sample_t sample;

    if (attitude_get_sample(&sample)) {
        return sample.angle.pitch - g_euler_angle_bias.pitch;
    }
    return g_euler_angle.pitch - g_euler_angle_bias.pitch;
}

float attitude_get_roll(void)
{
    attitude_sample_t sample;

    if (attitude_get_sample(&sample)) {
        return sample.angle.roll - g_euler_angle_bias.roll;
    }
    return g_euler_angle.roll - g_euler_angle_bias.roll;
}

bool attitude_get_sample(attitude_sample_t *sample)
{
    if (sample == NULL)
    {
        return false;
    }

    if (multicore_mode)
    {
        if (attitude_refresh_remote_sample())
        {
            *sample = g_remote_sample;
            return true;
        }
        return false;
    }

    sample->angle = g_euler_angle;
    sample->imu_data = cached_imu_data;
    sample->timestamp_ms = 0u;
    return (current_ops != NULL);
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
    attitude_sample_t sample;

    if (attitude_get_sample(&sample)) {
        return sample.imu_data;
    }
    return cached_imu_data;
}

// 设置多核模式（CM7_0调用，启用从RTE读取）
void attitude_set_multicore_mode(bool enable)
{
    multicore_mode = enable;
}
