#ifndef _ALGO_PILOT_TURN_H_
#define _ALGO_PILOT_TURN_H_

#include "zf_common_typedef.h"
#include "pid.h"
#include "filter.h"

typedef struct {
    pid_t turn_gyro_controller;
    pid_t turn_angle_controller;

    float target_gyro;
    float target_angle;

    float actual_gyro;
    float actual_angle;

    float output_gyro;

    filter_lp1_t turn_gyro_lpf;
    filter_lp1_t turn_gyro_d_err_lpf;
    filter_lp1_t turn_angle_d_lpf;
} turn_controller_t;

void turn_init(void);
void turn_control_loop(void);
void turn_reset(void);
float turn_get_output(void);

void turn_set_target(float target_angle, float target_gyro);
void turn_set_angle_pid(const pid_param_t *param);
void turn_set_gyro_pid(const pid_param_t *param);

volatile pid_param_t *turn_get_angle_pid(void);
volatile pid_param_t *turn_get_gyro_pid(void);

#endif

