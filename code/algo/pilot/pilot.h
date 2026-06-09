#ifndef _ALGO_PILOT_PILOT_H_
#define _ALGO_PILOT_PILOT_H_

#include "motor.h"

#define PILOT_DEFAULT_DISARM_DUTY (500.0f)
#define PILOT_HOVER_DUTY_H600_MM  (600.0f)
#define PILOT_HOVER_DUTY_H1100_MM (1100.0f)
#define PILOT_HOVER_DUTY_AT_600   (720.0f)
#define PILOT_HOVER_DUTY_AT_1100  (730.0f)

typedef struct
{
    float hover_duty;
    float disarm_duty;
} pilot_config_t;

typedef struct
{
    motor_obj_t *motor_lf_obj;
    motor_obj_t *motor_lb_obj;
    motor_obj_t *motor_rf_obj;
    motor_obj_t *motor_rb_obj;
    pilot_config_t config;
    uint8 pilot_on;
} pilot_controller_t;

void pilot_init(void);
void pilot_control_loop(void);
void pilot_set_hover_duty(float hover_duty);

#endif

