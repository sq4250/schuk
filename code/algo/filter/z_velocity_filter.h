#include "zf_common_debug.h"
#include "filter.h"

// 使用简化的三状态卡尔曼滤波：估计位置、速度和加速度零偏

typedef struct {
    // 卡尔曼滤波器状态 [position, velocity, accel_bias]
    float position;     // 估计的高度位置 (mm)
    float velocity;     // 估计的速度 (mm/s)
    float accel_bias;   // 加速度零偏 (mm/s^2)
    float P[3][3];      // 协方差矩阵

    // 调试输出
    float accel_vel;    // 加速度积分速度
    float tof_vel;      // TOF差分速度，仅用于调试观察

    // 参数
    float process_noise_vel;    // 速度过程噪声
    float process_noise_bias;   // 零偏过程噪声
    float measure_noise_tof;    // TOF位置测量噪声
    float init_gravity;         // 初始重力加速度值(mm/s^2)
    float accel_dt;             // 加速度积分周期(s)
    float tof_dt;               // TOF更新周期(s)
    float tof_last_pos;         // 上次TOF位置
} z_velocity_filter_t;

void z_velocity_filter_init(float process_noise_vel, float process_noise_bias, float measure_noise_tof, float accel_dt, float tof_dt);
void z_velocity_filter_update();
float z_velocity_filter_read();
float z_velocity_filter_read_accel();
float z_velocity_filter_read_tof();
float z_velocity_filter_read_bias();
// 设置多核模式（CM7_0调用，启用从RTE读取）
void z_velocity_filter_set_multicore_mode(bool enable);
