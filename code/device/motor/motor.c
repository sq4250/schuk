#include "motor.h"
#include "utils.h"
#include "zf_driver_delay.h"

#if 0
static void motor_calib(motor_obj_t *motor);
#endif

motor_obj_t motor_init(pwm_channel_enum pwm_pin, vuint32 freq, vuint32 min_duty, vuint32 max_duty)
{
    motor_obj_t motor;

    motor.pwm_pin = pwm_pin;
    motor.freq = freq;
    motor.min_duty = min_duty;
    motor.max_duty = max_duty;

    pwm_init(motor.pwm_pin, motor.freq, min_duty); // am32电调需要先设置最小占空比启动
    motor.status = 1;
    return motor;
}

void motor_set_pwm(motor_obj_t *motor, vint32 duty)
{
    if (motor->status == 0) // 未初始化
    {
        return;
    }

    CLAMP(duty, motor->min_duty, motor->max_duty);

    pwm_set_duty(motor->pwm_pin, duty);
}

#if 0
// am32电调校准
static void motor_calib(motor_obj_t *motor)
{
    pwm_set_duty(motor->pwm_pin, motor->max_duty);
    system_delay_ms(3000);
    pwm_set_duty(motor->pwm_pin, motor->min_duty);
    system_delay_ms(3000);
}
#endif