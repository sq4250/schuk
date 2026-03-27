#ifndef _ALGO_FLOW_HANDLER_H_
#define _ALGO_FLOW_HANDLER_H_

#include "zf_common_typedef.h"

// 光流处理器配置参数结构体
typedef struct {
    // 基础换算比例 (Scale)
    float scale_x_fwd;   // 机身 X 轴 (前后) 光流换算比例
    float scale_y_side;  // 机身 Y 轴 (左右) 光流换算比例
    
    // 时间同步
    float delay_s;       // 光流数据相对陀螺仪的系统延迟 (s)
    uint32 dt_ms;        // 光流传感器硬件采样周期 (ms)
    
    // 物理安装偏差 (m)，以机身为原点 (X=前, Y=右/左, Z=下)
    float offset_x;      // 偏前后的物理安装偏差
    float offset_y;      // 偏左右的物理安装偏差
    float offset_z;      // 偏机身重心的下方距离
    
    // EKF 调节参数
    float kf_q_vel;      // 速度过程噪声 (信任光流的程度)
    float kf_q_bias;     // 零偏过程噪声 (学习零偏的速度)
} flow_param_t;

void flow_handler_init(const flow_param_t *param);
void flow_handler_callback(void);

#endif
