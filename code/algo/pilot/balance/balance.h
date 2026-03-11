#ifndef _ALGO_PILOT_BALANCE_H_
#define _ALGO_PILOT_BALANCE_H_

#include "zf_common_typedef.h"
#include "pid.h"

typedef struct {
    pid_t pitch_gyro_controller;
    pid_t pitch_angle_controller;
    pid_t roll_gyro_controller;
    pid_t roll_angle_controller;
    
    float target_pitch_gyro, target_roll_gyro;
    float target_pitch_angle, target_roll_angle;

    float actual_pitch_gyro, actual_roll_gyro;
    float actual_pitch_angle, actual_roll_angle;

    float output_pitch_gyro, output_roll_gyro;
} balance_controller_t;

void balance_init(void);
void balance_control_loop(void);
void balance_reset(void);

float balance_get_pitch_output(void);
float balance_get_roll_output(void);

// ---------------- 调参与控制接口 ----------------
// 设置目标姿态
void balance_set_target(float target_pitch, float target_roll);
void balance_set_pitch_angle_pid(const pid_param_t *param);
void balance_set_pitch_gyro_pid(const pid_param_t *param);
void balance_set_roll_angle_pid(const pid_param_t *param);
void balance_set_roll_gyro_pid(const pid_param_t *param);

volatile pid_param_t * balance_get_pitch_angle_pid(void);
volatile pid_param_t * balance_get_pitch_gyro_pid(void);
volatile pid_param_t * balance_get_roll_angle_pid(void);
volatile pid_param_t * balance_get_roll_gyro_pid(void);

#endif

