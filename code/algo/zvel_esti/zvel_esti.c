#include "zvel_esti.h"
#include "device_manager.h"
#include "attitude.h"
#include "phys_const.h"
#include "tfmini.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static zvel_esti_t esti;

static void zvel_esti_predict(void)
{
    // --- 1. 获取基础数据 ---
    imu_data_t imu_data = attitude_get_imu_data();
    float roll_rad = attitude_get_roll() * DEG_TO_RAD_F;
    float pitch_rad = attitude_get_pitch() * DEG_TO_RAD_F;
    float cr = cosf(roll_rad);
    float sr = sinf(roll_rad);
    float cp = cosf(pitch_rad);
    float sp = sinf(pitch_rad);
    
    // 采样周期，单位：秒 (假设 esti.accel_period 是 ms)
    float dt = (float)esti.accel_period * 0.001f;
    float dt2 = dt * dt;
    float k = 0.5f * dt2; // 耦合项系数

    // 坐标转换：机体加速度 -> 世界坐标系 (Z轴)
    // 这个公式提取了旋转矩阵的最后一行：R[2][0]*ax + R[2][1]*ay + R[2][2]*az
    float accel_z_world_mps2 = (-sp) * imu_data.accel_x +
                               (sr * cp) * imu_data.accel_y +
                               (cr * cp) * imu_data.accel_z;

    // 转换为 mm/s^2 并扣除重力和当前的零偏估计
    // 注意：esti.init_gravity 如果是 m/s^2，需要 *1000
    float a_input = (accel_z_world_mps2 - esti.init_gravity) * 1000.0f - esti.accel_bias;

    // 状态预测 (State Prediction) 
    float last_v = esti.velocity;
    esti.position += last_v * dt + 0.5f * a_input * dt * dt;
    esti.velocity += a_input * dt;
    // esti.accel_bias += 0; // 假设零偏在预测步保持不变

    // 用于记录输出的数据
    esti.accel_vel = esti.velocity;

    // 协方差预测 (Covariance Prediction: P = F*P*F' + Q) 
    // 为了性能，我们手动展开 3x3 矩阵运算 P = F*P*F'
    // 定义中间变量保存旧的 P 矩阵元素
    float p00 = esti.P[0][0]; float p01 = esti.P[0][1]; float p02 = esti.P[0][2];
    float p10 = esti.P[1][0]; float p11 = esti.P[1][1]; float p12 = esti.P[1][2];
    float p20 = esti.P[2][0]; float p21 = esti.P[2][1]; float p22 = esti.P[2][2];

    // M = F * P
    float m00 = p00 + dt * p01 - k * p02;
    float m01 = p01 + dt * p11 - k * p12;
    float m02 = p02 + dt * p12 - k * p22;
    float m10 = p01 - dt * p02; // 利用对称性 p10 = p01
    float m11 = p11 - dt * p12;
    float m12 = p12 - dt * p22;
    float m20 = p02;
    float m21 = p12;
    float m22 = p22;

    // P = M * F' + Q
    // 强制保持对称更新
    esti.P[0][0] = m00 + dt * m01 - k * m02 + 0.01f * esti.process_noise_vel * dt2 * dt2;
    esti.P[0][1] = m01 - dt * m02;
    esti.P[0][2] = m02;

    esti.P[1][0] = esti.P[0][1]; // 强制对称
    esti.P[1][1] = m11 - dt * m12 + esti.process_noise_vel * dt;
    esti.P[1][2] = m12;

    esti.P[2][0] = esti.P[0][2]; // 强制对称
    esti.P[2][1] = esti.P[1][2]; // 强制对称
    esti.P[2][2] = m22 + esti.process_noise_bias * dt;
}

void zvel_esti_update(void)
{
    static float tof_pos = 0.0f;
    float roll_rad = attitude_get_roll() * DEG_TO_RAD_F;
    float pitch_rad = attitude_get_pitch() * DEG_TO_RAD_F;
    float tof_raw;
    float cr = cosf(roll_rad);
    float cp = cosf(pitch_rad);
    float cos_tilt = cr * cp;
    float dz;
    static uint16 lock_tick = 0;

    if (esti.tof_device == NULL) {
        return;
    }

    tof_raw = tfmini_read(esti.tof_device, NULL);

    tof_pos = tof_raw * cos_tilt;
    dz = esti.offset_x * sinf(pitch_rad) -
         esti.offset_y * sinf(roll_rad) * cosf(pitch_rad) +
         esti.offset_z * (cosf(roll_rad) * cosf(pitch_rad)); // 计算安装偏移对测距的影响
    float raw_tof_pos = tof_pos + dz; // 拿到未经滤波的真实高度

    // 始终把 raw_tof_pos 送给滤波器更新历史状态，避免锁定结束后输出滞后的旧数据引起残差炸裂
    // 用未经滤波的数据看有没有遭遇突变（比如从台阶飞过）
    float y_raw = raw_tof_pos - esti.position;

    if(fabsf(y_raw) > Y_LIMIT) {
        lock_tick = LOCK_TIMES;
    }
    
    // 计算原始的卡尔曼增益
    float S = esti.P[0][0] + esti.measure_noise_tof;
    float K[3];
    K[0] = esti.P[0][0] / S; // 位置增益
    K[1] = esti.P[1][0] / S; // 速度增益
    K[2] = esti.P[2][0] / S; // 零偏增益

    tof_pos = filter_bw2_calc(&esti.tof_pos_bw2, raw_tof_pos);
    float y = tof_pos - esti.position; // 正常模式用平滑残差

    if (lock_tick > 0U) {
        lock_tick--;
        // 突变保护
        // 既然遇到了高度突变，强行把“对速度和零偏的增益设为0”，这样速度完全不受假残差的影响
        K[1] = 0.0f;
        K[2] = 0.0f;
        // 同时放大位置增益，让位置快速（按照设定的权重）跟随真实的台面高度
        K[0] = LOCK_UPDATE_ALPHA;
        y = y_raw; // 锁定期间直接对齐未滤波的坚实表面，避免被滞后的滤波器拖后腿
    }

    // 更新状态向量
    esti.position += K[0] * y;
    esti.velocity += K[1] * y;
    esti.accel_bias += K[2] * y;

    // 更新协方差矩阵
    float p00 = esti.P[0][0];
    float p01 = esti.P[0][1];
    float p02 = esti.P[0][2];

    // P[0][x] 项更新
    esti.P[0][0] -= K[0] * p00;
    esti.P[0][1] -= K[0] * p01;
    esti.P[0][2] -= K[0] * p02;
    
    // P[1][x] 项更新 (这里修正了速度的不确定性)
    esti.P[1][0] -= K[1] * p00;
    esti.P[1][1] -= K[1] * p01;
    esti.P[1][2] -= K[1] * p02;
    
    // P[2][x] 项更新 (这里修正了零偏的不确定性)
    esti.P[2][0] -= K[2] * p00;
    esti.P[2][1] -= K[2] * p01;
    esti.P[2][2] -= K[2] * p02;
}

void zvel_esti_init(float process_noise_vel,
                    float process_noise_bias,
                    float measure_noise_tof,
                    uint16 accel_period,
                    uint16 tof_period)
{
    imu_data_t imu_data = attitude_get_imu_data();
    float gravity_norm;

    memset(&esti, 0, sizeof(esti));
    // 给初始
    esti.P[0][0] = 100.0f; // 位置的不确定性 (mm)
    esti.P[1][1] = 100.0f; // 速度的不确定性 (mm/s)
    esti.P[2][2] = 1.0f;   // 零偏的不确定性

    esti.process_noise_vel = process_noise_vel;
    esti.process_noise_bias = process_noise_bias;
    esti.measure_noise_tof = measure_noise_tof;
    esti.accel_period = (accel_period == 0U) ? 1U : accel_period;
    esti.tof_period = tof_period;
    esti.tof_device = device_get(DEVICE_TFMINI);

    filter_bw2_init(&esti.tof_pos_bw2, 1000.0f / (float)esti.tof_period, 10.0f);
    filter_bw2_init(&esti.output_vel_bw2, 1000.0f / (float)esti.accel_period, 10.0f);
    filter_bw2_init(&esti.accel_bw2, 1000.0f / (float)esti.accel_period, 10.0f);

    gravity_norm = sqrtf(imu_data.accel_x * imu_data.accel_x +
                         imu_data.accel_y * imu_data.accel_y +
                         imu_data.accel_z * imu_data.accel_z);
    if (gravity_norm > 8.0f && gravity_norm < 11.0f) {
        esti.init_gravity = gravity_norm;
    } else {
        esti.init_gravity = GRAVITY_MSS;
    }

    esti.offset_x = 50.0f;
    esti.offset_y = 0.0f;
    esti.offset_z = 0.0f;
}

void zvel_esti_process() {
    static uint16 tick_predict = 0;
    static uint16 tick_update = 0;

    if(++tick_predict >= esti.accel_period) {
        tick_predict = 0;
        zvel_esti_predict();
    }

    if(++tick_update >= esti.tof_period) {
        tick_update = 0;
        zvel_esti_update();
    }
}

float zvel_esti_read_position(void)
{
    return esti.position;
}

float zvel_esti_read(void)
{
    // return filter_bw2_calc(&esti.output_vel_bw2, esti.velocity);
    return esti.velocity;
}

float zvel_esti_read_accel(void)
{
    return esti.accel_vel;
}

float zvel_esti_read_tof(void)
{
    return esti.tof_vel;
}

float zvel_esti_read_bias(void)
{
    return esti.accel_bias;
}
