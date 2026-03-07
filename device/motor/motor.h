#ifndef _DEVICE_MOTOR_H_
#define _DEVICE_MOTOR_H_

#include "zf_driver_pwm.h"
#include "zf_common_typedef.h"
#include "zf_driver_gpio.h"

// Sentinel for "no direction pin" when board libraries do not provide NC.
#ifndef NC
#define NC ((gpio_pin_enum)(-1))
#endif

typedef struct
{
    pwm_channel_enum pwm_pin;
    gpio_pin_enum dir_pin;
    uint32 freq;
    uint8 status;
    uint8 use_dir;
    uint8 dir_reverse;
    uint32 min_duty;
    uint32 max_duty;
} motor_obj_t;

typedef enum
{
    MOTOR_TYPE_PWM_ONLY = 0,
    MOTOR_TYPE_PWM_DIR = 1,
} motor_type_enum;

motor_obj_t motor_init(motor_type_enum type,
                       pwm_channel_enum pwm_pin,
                       gpio_pin_enum dir_pin,
                       uint32 freq,
                       uint32 min_duty,
                       uint32 max_duty,
                       uint8 dir_reverse);

void motor_set_duty(motor_obj_t *motor, int32 duty);

#endif