#ifndef _ALGO_PILOT_BALANCE_H_
#define _ALGO_PILOT_BALANCE_H_

#include "zf_common_typedef.h"
#include "pid.h"
#include "filter.h"

typedef struct {
    pid_t pitch_gyro_controller;
    pid_t pitch_angle_controller;
    pid_t roll_gyro_controller;
    pid_t roll_angle_controller;
    pid_t pitch_speed_controller;
    pid_t roll_speed_controller;
    pid_t pitch_position_controller;
    pid_t roll_position_controller;

    float target_pitch_gyro, target_roll_gyro;
    float target_pitch_angle, target_roll_angle;
    float target_pitch_speed, target_roll_speed;
    float target_pitch_position, target_roll_position;

    float actual_pitch_gyro, actual_roll_gyro;
    float actual_pitch_angle, actual_roll_angle;
    float actual_pitch_speed, actual_roll_speed;
    float actual_pitch_position, actual_roll_position;

    float output_pitch_gyro, output_roll_gyro;

    filter_bw2_t pitch_gyro_lpf, roll_gyro_lpf;
    filter_lp1_t pitch_gyro_d_err_lpf, roll_gyro_d_err_lpf;
    filter_lp1_t pitch_angle_d_lpf,  roll_angle_d_lpf;
    filter_lp1_t pitch_speed_lpf,    roll_speed_lpf;
    filter_lp1_t pitch_speed_d_err_lpf, roll_speed_d_err_lpf;
    filter_bw2_t pitch_speed_bw2,    roll_speed_bw2;
    filter_bw2_t pitch_speed_d_err_bw2, roll_speed_d_err_bw2;
    filter_bw2_t pitch_position_d_bw2, roll_position_d_bw2;
} balance_controller_t;

void  balance_init(void);
void  balance_control_loop(void);
void  balance_reset(void);

float balance_get_pitch_output(void);
float balance_get_roll_output(void);

void  balance_freeze(void);
void  balance_thaw(void);

#endif
