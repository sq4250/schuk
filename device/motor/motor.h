#ifndef _DEVICE_MOTOR_H_
#define _DEVICE_MOTOR_H_

#include "zf_driver_pwm.h"
#include "zf_common_typedef.h"
#include "zf_driver_gpio.h"

typedef struct
{
    pwm_channel_enum pwm_pin;
    vuint32 freq;
    vuint8 status;
    vuint32 min_duty;
    vuint32 max_duty;
} motor_obj_t;

motor_obj_t motor_init(pwm_channel_enum pwm_pin, vuint32 freq, vuint32 min_duty, vuint32 max_duty);
void motor_set_pwm(motor_obj_t *motor, vint32 duty);

#endif