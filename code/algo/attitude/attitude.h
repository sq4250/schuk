#ifndef _ALGO_ATTITUDE_H_
#define _ALGO_ATTITUDE_H_

#include "zf_common_typedef.h"
#include "imu.h"

typedef struct
{
    float roll;
    float pitch;
    float yaw;
} euler_angle_t;

typedef struct
{
    euler_angle_t angle;
    imu_data_t imu_data;
    uint32_t timestamp_ms;
} attitude_sample_t;

typedef enum
{
    ATTITUDE_EKF,
    ATTITUDE_MADGWICK,
    ATTITUDE_MAHONY,
    ATTITUDE_SFLP         // IMU660RC 硬件四元数直出，跳过软件融合
} Attitude_algorithm;

// Attitude 算法 VTable 接口
typedef struct {
    void (*init)(void);
    void (*update)(imu_data_t data);
    float (*get_roll)(void);
    float (*get_pitch)(void);
    float (*get_yaw)(void);
} attitude_ops_t;

// 初始化姿态解算
void attitude_init(Attitude_algorithm algo);

// 循环调用更新姿态
void attitude_cal(void);

// 获取校正后的输出姿态角
float attitude_get_yaw(void);
float attitude_get_pitch(void);
float attitude_get_roll(void);
bool attitude_get_sample(attitude_sample_t *sample);

// 设置/获取欧拉角 bias（用于补偿 IMU 物理安装误差）
void attitude_set_angle_bias(float roll_bias, float pitch_bias, float yaw_bias);
euler_angle_t attitude_get_angle_bias(void);

// 获取本轮姿态解算使用的 IMU 数据
imu_data_t attitude_get_imu_data(void);

// 设置多核模式（CM7_0调用此函数启用从RTE读取姿态数据）
void attitude_set_multicore_mode(bool enable);

#endif
