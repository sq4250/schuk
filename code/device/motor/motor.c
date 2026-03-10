#include "motor.h"
#include "utils.h"
#include "zf_driver_delay.h"

// #if 0
// static void motor_calib(motor_obj_t *motor);
// #endif

motor_obj_t motor_init(motor_type_enum type,
                       pwm_channel_enum pwm_pin,
                       gpio_pin_enum dir_pin,
                       uint32 freq,
                       uint32 min_duty,
                       uint32 max_duty,
                       uint8 dir_reverse)
{
    motor_obj_t motor;

    motor.pwm_pin = pwm_pin;
    motor.dir_pin = dir_pin;
    motor.freq = freq;
    motor.use_dir = 0;
    motor.dir_reverse = 0;
    motor.min_duty = min_duty;
    motor.max_duty = max_duty;
    motor.current_duty = 0;
    motor.status = 0;

    if ((type == MOTOR_TYPE_PWM_DIR) && (dir_pin != NC))
    {
        motor.use_dir = 1;
        motor.dir_reverse = (dir_reverse != 0);
        motor.min_duty = 0;
        motor.current_duty = 0;

        pwm_init(motor.pwm_pin, motor.freq, 0);
        if (motor.use_dir)
        {
            gpio_init(motor.dir_pin, GPO, 0, GPO_PUSH_PULL);
        }
    }
    else
    {
        // PWM-only 模式下 dir 参数无效，默认输出 min_duty 以兼容 ESC 启动行为。
        motor.dir_pin = NC;
        motor.use_dir = 0;
        motor.dir_reverse = 0;
        motor.current_duty = (int32)min_duty;
        pwm_init(motor.pwm_pin, motor.freq, min_duty);
    }

    motor.status = 1;
    return motor;
}

void motor_set_duty(motor_obj_t *motor, int32 duty)
{
    if ((motor == NULL) || (motor->status == 0)) // 未初始化
    {
        return;
    }

    if (motor->use_dir)
    {
        uint8 dir_level;
        int32 abs_duty = (duty < 0) ? -duty : duty;
        CLAMP(abs_duty, (int32)motor->min_duty, (int32)motor->max_duty);

        dir_level = (duty >= 0) ? GPIO_HIGH : GPIO_LOW;
        if (motor->dir_reverse)
        {
            dir_level = !dir_level;
        }

        gpio_set_level(motor->dir_pin, dir_level);
        pwm_set_duty(motor->pwm_pin, (uint32)abs_duty);
        motor->current_duty = (duty >= 0) ? abs_duty : -abs_duty;
        return;
    }

    CLAMP(duty, (int32)motor->min_duty, (int32)motor->max_duty);
    pwm_set_duty(motor->pwm_pin, (uint32)duty);
    motor->current_duty = duty;
}

int32 motor_get_duty(const motor_obj_t *motor)
{
    if ((motor == NULL) || (motor->status == 0))
    {
        return 0;
    }

    return motor->current_duty;
}

// #if 0
// am32电调校准
// static void motor_calib(motor_obj_t *motor)
// {
//     pwm_set_duty(motor->pwm_pin, motor->max_duty);
//     system_delay_ms(3000);
//     pwm_set_duty(motor->pwm_pin, motor->min_duty);
//     system_delay_ms(3000);
// }
// #endif
