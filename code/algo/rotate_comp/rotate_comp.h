#ifndef _ALGO_ROTATE_COMP_H_
#define _ALGO_ROTATE_COMP_H_

#include "zf_common_typedef.h"
#include "filter.h"

// 陀螺仪历史数据缓冲区大小(必须是2的幂，或者注意取余)。取64通常足够覆盖几十毫秒的延迟。
#define ROTATE_COMP_GYRO_BUF_SIZE 64

typedef struct
{
    float comp_flow_x;  // 补偿后的光流X(弧度或像素)
    float comp_flow_y;  // 补偿后的光流Y(弧度或像素)

    float k_x;          // X轴补偿标定系数
    float k_y;          // Y轴补偿标定系数

    // 用于对齐延迟的陀螺仪历史环形缓冲区
    float gyro_x_buf[ROTATE_COMP_GYRO_BUF_SIZE];
    float gyro_y_buf[ROTATE_COMP_GYRO_BUF_SIZE];
    uint16  buf_head;      // 缓冲区写入头指针
    uint16  delay_samples; // 光流数据相对于陀螺仪数据的延迟样本数

    // 巴特沃斯滤波器
    filter_lp1_t filter_x;
} rotate_comp_t;

void rotate_comp_init(float k_x, float k_y, uint16 delay_samples);
float rotate_comp_x(float flow_x, uint16 delay);
float rotate_comp_y(float flow_y);

#endif