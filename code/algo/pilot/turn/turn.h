#ifndef _ALGO_PILOT_TURN_H_
#define _ALGO_PILOT_TURN_H_

#include "zf_common_typedef.h"
#include "pid.h"
#include "filter.h"

typedef struct {
    pid_t turn_angle_controller;
    pid_t turn_gyro_controller;

    float target_angle, target_gyro;
    float actual_angle, actual_gyro;

    float output_gyro;

    // 滤波器
    filter_lp1_t turn_gyro_lpf;           // 角速度环：角速度测量值滤波
    filter_lp1_t turn_gyro_d_err_lpf;     // 角速度环：微分项滤波
    filter_lp1_t turn_angle_d_lpf;        // 角度环：微分项(角速度)滤波
} turn_controller_t;

void turn_init(void);
void turn_control_loop(void);
void turn_reset(void);
float turn_get_output(void);

// ---------------- 调参与控制接口 ----------------
// 设置目标转向角与角速度
void turn_set_target(float target_angle, float target_gyro);
void turn_set_angle_pid(const pid_param_t *param);
void turn_set_gyro_pid(const pid_param_t *param);

pid_param_t * turn_get_angle_pid(void);
pid_param_t * turn_get_gyro_pid(void);

#endif

