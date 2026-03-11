#ifndef _ALGO_PILOT_TURN_H_
#define _ALGO_PILOT_TURN_H_

#include "zf_common_typedef.h"
#include "pid.h"

typedef struct {
    pid_t turn_angle_controller;
    pid_t turn_gyro_controller;

    float target_angle, target_gyro;
    float actual_angle, actual_gyro;

    float output_gyro;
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

