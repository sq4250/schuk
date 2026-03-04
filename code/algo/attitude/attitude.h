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

typedef enum
{
    ATTITUDE_EKF,
    ATTITUDE_MADGWICK,
    ATTITUDE_MAHONY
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
void attitude_cal();

// 手动触发误差与平衡点偏置校准，需在车体处于物理平衡静止状态时调用
void attitude_calibrate_bias(void);

// 获取校正后的输出姿态角
float attitude_get_yaw();
float attitude_get_pitch();
float attitude_get_roll();

// 获取本轮姿态解算使用的 IMU 数据
imu_data_t attitude_get_imu_data(void);

extern euler_angle_t g_euler_angle;
extern euler_angle_t g_euler_angle_bias;

#endif
