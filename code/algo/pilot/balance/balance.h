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

    filter_bw2_t pitch_gyro_lpf;
    filter_bw2_t roll_gyro_lpf;
    filter_lp1_t pitch_gyro_d_err_lpf;
    filter_lp1_t roll_gyro_d_err_lpf;
    filter_lp1_t pitch_angle_d_lpf;
    filter_lp1_t roll_angle_d_lpf;
    filter_lp1_t pitch_speed_lpf;
    filter_lp1_t roll_speed_lpf;
    filter_lp1_t pitch_speed_d_err_lpf;
    filter_lp1_t roll_speed_d_err_lpf;
    filter_bw2_t pitch_speed_bw2;
    filter_bw2_t roll_speed_bw2;
    filter_bw2_t pitch_speed_d_err_bw2;
    filter_bw2_t roll_speed_d_err_bw2;
    filter_bw2_t pitch_position_d_bw2;
    filter_bw2_t roll_position_d_bw2;
} balance_controller_t;

void balance_init(void);
void balance_control_loop(void);
void balance_reset(void);

float balance_get_pitch_output(void);
float balance_get_roll_output(void);
float balance_get_pitch_speed_output(void);
float balance_get_roll_speed_output(void);
float balance_get_pitch_speed_actual(void);
float balance_get_roll_speed_actual(void);

void balance_set_target(float target_pitch, float target_roll);
void balance_set_pitch_speed_target(float target_pitch_speed);
void balance_set_roll_speed_target(float target_roll_speed);
void balance_set_speed_target(float target_pitch_speed, float target_roll_speed);
float balance_get_pitch_speed_target(void);
float balance_get_roll_speed_target(void);
void balance_set_pitch_angle_pid(const pid_param_t *param);
void balance_set_pitch_gyro_pid(const pid_param_t *param);
void balance_set_roll_angle_pid(const pid_param_t *param);
void balance_set_roll_gyro_pid(const pid_param_t *param);
void balance_set_pitch_speed_pid(const pid_param_t *param);
void balance_set_roll_speed_pid(const pid_param_t *param);

void balance_set_pitch_position_pid(const pid_param_t *param);
void balance_set_roll_position_pid(const pid_param_t *param);

volatile pid_param_t *balance_get_pitch_angle_pid(void);
volatile pid_param_t *balance_get_pitch_gyro_pid(void);
volatile pid_param_t *balance_get_roll_angle_pid(void);
volatile pid_param_t *balance_get_roll_gyro_pid(void);
volatile pid_param_t *balance_get_pitch_speed_pid(void);
volatile pid_param_t *balance_get_roll_speed_pid(void);
volatile pid_param_t *balance_get_pitch_position_pid(void);
volatile pid_param_t *balance_get_roll_position_pid(void);

#endif
