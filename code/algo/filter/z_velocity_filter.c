#include "z_velocity_filter.h"
#include "device_manager.h"
#include "attitude.h"
#include "vl53l0x.h"
#include "rte.h"

#include <math.h>

static z_velocity_filter_t filter;
static bool multicore_mode = false;
static rte_z_velocity_t remote_z_velocity = {0};
static bool remote_z_velocity_valid = false;

static bool z_velocity_refresh_remote_cache(void)
{
    rte_z_velocity_t zvel;

    if (!multicore_mode)
    {
        return false;
    }

    if (rte_read_z_velocity(&zvel))
    {
        remote_z_velocity = zvel;
        remote_z_velocity_valid = true;
    }

    return remote_z_velocity_valid;
}

void z_velocity_filter_init(float process_noise_vel, float process_noise_bias, float measure_noise_tof, float accel_dt, float tof_dt)
{
    // 初始化状态
    filter.velocity = 0.0f;
    filter.accel_bias = 0.0f;

    // 初始化协方差矩阵
    filter.P[0][0] = 100.0f;  // 速度方差
    filter.P[0][1] = 0.0f;
    filter.P[1][0] = 0.0f;
    filter.P[1][1] = 100.0f;  // 零偏方差

    // 调试输出
    filter.accel_vel = 0.0f;
    filter.tof_vel = 0.0f;

    // 参数
    filter.process_noise_vel = process_noise_vel;
    filter.process_noise_bias = process_noise_bias;
    filter.measure_noise_tof = measure_noise_tof;
    filter.accel_dt = accel_dt;
    filter.tof_dt = tof_dt;

    // 初始采集重力加速度值
    imu_data_t imu_data = attitude_get_imu_data();
    filter.init_gravity = sqrtf(imu_data.accel_x * imu_data.accel_x
                                + imu_data.accel_y * imu_data.accel_y
                                + imu_data.accel_z * imu_data.accel_z);

    // 初始化TOF位置
    filter.tof_last_pos = vl53l0x_read(device_get(DEVICE_VL53L0X), NULL);
}

void z_velocity_filter_update()
{
    float dt = filter.accel_dt;

    // 采集IMU数据和姿态角
    imu_data_t imu_data = attitude_get_imu_data();
    float roll = attitude_get_roll();
    float pitch = attitude_get_pitch();

    // 将加速度从机体坐标系转换到世界坐标系的Z轴分量
    float cos_roll = cosf(roll);
    float sin_roll = sinf(roll);
    float cos_pitch = cosf(pitch);
    float sin_pitch = sinf(pitch);

    float accel_z_world = -sin_pitch * imu_data.accel_x
                        + sin_roll * cos_pitch * imu_data.accel_y
                        + cos_roll * cos_pitch * imu_data.accel_z;

    // 减去重力和零偏
    float accel = accel_z_world - filter.init_gravity - filter.accel_bias;

    // ========== 预测步骤 ==========
    // 状态预测: x = [v, b]^T
    // v_k = v_{k-1} + (a - b) * dt
    // b_k = b_{k-1}
    float velocity_pred = filter.velocity + accel * dt;
    float bias_pred = filter.accel_bias;

    // 协方差预测: P_k = F * P_{k-1} * F^T + Q
    // F = [1, -dt; 0, 1]
    float P00 = filter.P[0][0];
    float P01 = filter.P[0][1];
    float P10 = filter.P[1][0];
    float P11 = filter.P[1][1];

    float P00_pred = P00 - dt * (P01 + P10) + dt * dt * P11 + filter.process_noise_vel;
    float P01_pred = P01 - dt * P11;
    float P10_pred = P10 - dt * P11;
    float P11_pred = P11 + filter.process_noise_bias;

    // 保存加速度积分速度（用于调试）
    filter.accel_vel = velocity_pred;

    // ========== 更新步骤（TOF速度测量） ==========
    uint8 tof_updated = 0;
    float tof_pos = vl53l0x_read(device_get(DEVICE_VL53L0X), &tof_updated);

    if (tof_updated) {
        // 计算TOF速度
        float tof_vel_meas = (tof_pos - filter.tof_last_pos) / filter.tof_dt;
        filter.tof_vel = tof_vel_meas;
        filter.tof_last_pos = tof_pos;

        // 测量更新: z = v (直接测量速度)
        // H = [1, 0]
        float innovation = tof_vel_meas - velocity_pred;

        // 卡尔曼增益: K = P * H^T / (H * P * H^T + R)
        float S = P00_pred + filter.measure_noise_tof;
        if (S < 0.1f) S = 0.1f;

        float K0 = P00_pred / S;
        float K1 = P10_pred / S;

        // 状态更新
        filter.velocity = velocity_pred + K0 * innovation;
        filter.accel_bias = bias_pred + K1 * innovation;

        // 协方差更新: P = (I - K * H) * P
        filter.P[0][0] = (1.0f - K0) * P00_pred;
        filter.P[0][1] = (1.0f - K0) * P01_pred;
        filter.P[1][0] = P10_pred - K1 * P00_pred;
        filter.P[1][1] = P11_pred - K1 * P01_pred;
    } else {
        // 没有TOF更新，只用预测值
        filter.velocity = velocity_pred;
        filter.accel_bias = bias_pred;

        filter.P[0][0] = P00_pred;
        filter.P[0][1] = P01_pred;
        filter.P[1][0] = P10_pred;
        filter.P[1][1] = P11_pred;
    }

    // 限制零偏范围
    if (filter.accel_bias > 500.0f) filter.accel_bias = 500.0f;
    if (filter.accel_bias < -500.0f) filter.accel_bias = -500.0f;
}
float z_velocity_filter_read()
{
    if (multicore_mode) {
        if (z_velocity_refresh_remote_cache()) {
            return remote_z_velocity.velocity;
        }
    }
    return filter.velocity;
}

float z_velocity_filter_read_accel()
{
    if (multicore_mode) {
        if (z_velocity_refresh_remote_cache()) {
            return remote_z_velocity.velocity_accel;
        }
    }
    return filter.accel_vel;
}

float z_velocity_filter_read_tof()
{
    if (multicore_mode) {
        if (z_velocity_refresh_remote_cache()) {
            return remote_z_velocity.velocity_tof;
        }
    }
    return filter.tof_vel;
}

float z_velocity_filter_read_bias()
{
    if (multicore_mode) {
        if (z_velocity_refresh_remote_cache()) {
            return remote_z_velocity.bias;
        }
    }
    return filter.accel_bias;
}

void z_velocity_filter_set_multicore_mode(bool enable)
{
    multicore_mode = enable;
}
