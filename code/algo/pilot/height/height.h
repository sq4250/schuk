#ifndef _ALGO_PILOT_HEIGHT_H_
#define _ALGO_PILOT_HEIGHT_H_

#include "zf_common_typedef.h"
#include "pid.h"
#include "filter.h"

#define HEIGHT_DEADZONE 30.0f
#define HEIGHT_PID_SEGMENTS 3

typedef struct {
    float height;
    pid_param_t pid_param;
} height_pid_segment_t;

typedef struct {
    pid_t height_controller;

    float target_height;
    float actual_height;
    float output_throttle;
    float err_height;
    uint8 active_segment_index;
    uint8 sensor_valid;

    filter_lp1_t height_lpf;
    filter_lp1_t height_d_lpf;

    float last_height;

    height_pid_segment_t pid_segments[HEIGHT_PID_SEGMENTS];
} height_controller_t;

void height_init(void);
void height_control_loop(void);
void height_reset(void);

float height_get_throttle_output(void);
float height_get_err_height(void);
float height_get_actual_height(void);
uint8 height_get_active_segment_index(void);
uint8 height_get_sensor_valid(void);

void height_set_target(float target_height);
float height_get_target(void);
void height_set_height_pid(const pid_param_t *param);

void height_set_pid_segment(uint8 segment_index, float height, const pid_param_t *param);
const volatile height_pid_segment_t *height_get_pid_segment(uint8 segment_index);

volatile pid_param_t *height_get_height_pid(void);

#endif
