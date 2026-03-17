#ifndef _ALGO_PILOT_HEIGHT_H_
#define _ALGO_PILOT_HEIGHT_H_

#include "zf_common_typedef.h"
#include "pid.h"
#include "filter.h"

#define HEIGHT_DEADZONE 30.0f

typedef struct {
    pid_t height_controller;
    pid_t velocity_controller;

    float target_height;
    float actual_height;
    float target_velocity;
    float actual_velocity;
    float actual_acceleration;
    float output_throttle;
    float err_height;
    float err_velocity;
    uint8 sensor_valid;

    filter_lp1_t height_lpf;
    filter_lp1_t velocity_lpf;
    filter_lp1_t acceleration_lpf;
} height_controller_t;

void height_init(void);
void height_control_loop(void);
void height_reset(void);

float height_get_throttle_output(void);
float height_get_err_height(void);
float height_get_actual_height(void);
uint8 height_get_sensor_valid(void);

void height_set_target(float target_height);
float height_get_target(void);
void height_set_height_pid(const pid_param_t *param);
void height_set_velocity_pid(const pid_param_t *param);
void height_set_multicore_mode(bool enable);

volatile pid_param_t *height_get_height_pid(void);
volatile pid_param_t *height_get_velocity_pid(void);

#endif
