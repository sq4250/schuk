#ifndef _ALGO_PID_H_
#define _ALGO_PID_H_

#include "zf_common_typedef.h"

typedef struct
{
    float polarity; // 控制器极性 1 正常 -1 反向

    vuint8 err_limit_flag; // 误差限幅标志位
    float err;             // 本次误差值
    float last_err;        // 上次误差值
    float pre_last_err;    // 上上次误差值
    float err_max;         // 误差限幅值

    vuint8 integrate_limit_flag;      // 积分限幅标志位
    vuint8 integrate_separation_flag; // 积分分离标志位
    float integrate_max;              // 积分限幅值
    float integrate_separation_err;   // 积分分离误差值
    float integrate;                  // 积分值

    vuint8 control_output_limit_flag; // 控制输出限幅标志位
    float control_output;             // 控制输出值
    float last_control_output;        // 上次控制输出值
    float pre_last_control_output;    // 上上次控制输出值
    float control_output_max;         // 控制输出限幅值

    float expect;        // 期望值
    float last_expect;   // 上次期望值
    float feedback;      // 反馈值
    float last_feedback; // 上次反馈值

    float adaptable_kd;       // 自适应微分系数
    float dis_err;            // 微分项
    float dir_err_history[5]; // 微分项历史值

    float kp;
    float kp2; // 二次项kp
    float ki;
    float kd;
    float kd_ff; // 前馈微分系数

    // 时间
    vuint8 time_delta; // 控制器周期时间
    vuint8 run_flag;   // 控制器运行标志位
} pid_controller_t;

void pid_init(pid_controller_t *ctrller, const float *data);
void pid_init_bystruct(pid_controller_t *ctrller, const pid_controller_t *source);
void pid_position_controller(pid_controller_t *ctrller);

#endif