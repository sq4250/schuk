#ifndef _ALGO_FLOW_HANDLER_H_
#define _ALGO_FLOW_HANDLER_H_

#include "zf_common_typedef.h"

// 光流处理器配置参数结构体
typedef struct {
    // 基础换算比例 (Scale)
    float scale_pitch;   // 机身前后平移光流换算比例 (受 Pitch 影响)
    float scale_roll;    // 机身左右平移光流换算比例 (受 Roll 影响)
    
    // 时间同步
    float delay_s;       // 光流数据相对陀螺仪的系统延迟 (s)
    uint32 dt_ms;        // 光流传感器硬件采样周期 (ms)
    
    // 物理安装偏差 (m)，以机身为原点 (X=前, Y=右/左, Z=下)
    float offset_x;      // 偏前后的物理安装偏差
    float offset_y;      // 偏左右的物理安装偏差
    float offset_z;      // 偏机身重心的下方距离
    
    // 安装旋转朝向 (指定哪根轴正对机头)
    typedef enum {
        FLOW_DIR_POS_Y_FWD = 0,  // 出厂标定方向：光流 +Y 轴指向机头
        FLOW_DIR_NEG_X_FWD,      // 顺时针旋转90度：光流 -X 轴指向机头
        FLOW_DIR_NEG_Y_FWD,      // 顺时针旋转180度：光流 -Y 轴指向机头
        FLOW_DIR_POS_X_FWD       // 顺时针旋转270度：光流 +X 轴指向机头
    } flow_yaw_dir_e;
    flow_yaw_dir_e yaw_dir;      // 指定光流模块的哪根坐标轴正对着机头
    
    // EKF 调节参数
    float kf_q_vel;      // 速度过程噪声 (信任光流的程度)
    float kf_q_bias;     // 零偏过程噪声 (学习零偏的速度)
} flow_param_t;

void flow_handler_init(const flow_param_t *param);
void flow_handler_callback(void);

// 获取平滑融合后的本机平移线速度 (单位: m/s)
float flow_get_vel_pitch(void); // 获取机身前后平移速度 (对应Pitch，机身X轴，机头为正)
float flow_get_vel_roll(void);  // 获取机身左右平移速度 (对应Roll，机身Y轴)

#endif
