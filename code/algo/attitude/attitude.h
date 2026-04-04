#ifndef _ALGO_ATTITUDE_H_
#define _ALGO_ATTITUDE_H_

#include "zf_common_typedef.h"
#include "imu.h"
#include "shared_memory.h"

typedef struct
{
    float roll;
    float pitch;
    float yaw;
} euler_angle_t;

typedef struct
{
    float q0;
    float q1;
    float q2;
    float q3;
} quaternion_t;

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
    void (*get_quaternion)(float *q); // 输出四元数 q0, q1, q2, q3
} attitude_ops_t;

// 初始化姿态解算
void attitude_init(Attitude_algorithm algo);

// 循环调用更新姿态
void attitude_cal(void);

// 获取四元数
const quaternion_t* attitude_get_quaternion(void);

// 获取校正后的输出姿态角
float attitude_get_yaw(void);
float attitude_get_pitch(void);
float attitude_get_roll(void);

// 设置/获取欧拉角 bias（用于补偿 IMU 物理安装误差）
void attitude_set_angle_bias(float roll_bias, float pitch_bias, float yaw_bias);
euler_angle_t attitude_get_angle_bias(void);

// 获取本轮姿态解算使用的 IMU 数据
imu_data_t attitude_get_imu_data(void);

// 共享内存声明
SHARED_MEMORY_DECLARE(euler_angle_t, attitude);
SHARED_MEMORY_DECLARE(quaternion_t, attitude_quaternion);

#endif
