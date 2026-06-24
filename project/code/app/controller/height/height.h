#ifndef _ALGO_PILOT_HEIGHT_H_
#define _ALGO_PILOT_HEIGHT_H_

#include "zf_common_typedef.h"
#include "pid.h"
#include "filter.h"

#define HEIGHT_LIMIT_MM  (2000.0f)

typedef struct {
    pid_t velocity_controller;
    pid_t height_controller;

    float target_velocity;
    float target_height;

    float actual_velocity;
    float actual_height;

    float output_throttle;
    uint8 sensor_valid;

    filter_lp1_t velocity_lpf;
    filter_bw2_t velocity_bw2;
    filter_bw2_t velocity_d_bw2;
    filter_lp1_t velocity_d_lpf;
    filter_lp1_t height_lpf;
    filter_lp1_t height_d_lpf;
    filter_bw2_t height_d_bw2;
    filter_bw2_t height_bw2;
} height_controller_t;

void  height_init(void);
void  height_control_loop(void);
void  height_reset(void);

float height_get_throttle_output(void);

void  height_set_target(float target_height);
float height_get_target(void);

void  height_freeze(void);
void  height_thaw(void);

#endif
