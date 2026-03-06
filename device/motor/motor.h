#ifndef _DEVICE_MOTOR_H_
#define _DEVICE_MOTOR_H_

#include "zf_driver_pwm.h"
#include "zf_common_typedef.h"
#include "zf_driver_gpio.h"

typedef struct
{
    pwm_channel_enum pwm_pin;
    uint32 freq;
    uint8 status;
    uint32 min_duty;
    uint32 max_duty;
} motor_obj_t;

motor_obj_t motor_init(pwm_channel_enum pwm_pin, uint32 freq, uint32 min_duty, uint32 max_duty);
void motor_set_pwm(motor_obj_t *motor, int32 duty);

#endif