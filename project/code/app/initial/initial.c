#include "hal_imu.h"
#include "hal_motor.h"
#include "hal_tof.h"
#include "hal_flow.h"
#include "hal_uart.h"
#include "attitude.h"
#include "motor_pwm.h"

#define IMU_MODEL IMU_660RC_SFLP

/* ── 舵机/电调 (独立 PWM，非 hal_motor) ── */
#define PWM_LF  PWM_TIM0_CH0
#define PWM_LB  PWM_TIM0_CH1
#define PWM_RF  PWM_TIM0_CH2
#define PWM_RB  PWM_TIM0_CH3
#define PWM_FREQ    500
#define PWM_DUTY_MIN 500
#define PWM_DUTY_MAX 2500

motor_pwm_obj_t g_lf, g_lb, g_rf, g_rb;

void app_init(void)
{
    /* ── 1. 硬件抽象层 ── */
    hal_imu_init(IMU_MODEL);
    hal_motor_init();
    hal_tof_init();
    hal_uart_init();
    // hal_flow_init(SPI_1, SPI1_SCK, SPI1_MOSI, SPI1_MISO, GPIO_P06);  /* 有光流时打开 */

    /* ── 2. 算法模块 ── */
    attitude_init();

    /* ── 3. 舵机/电调 PWM ── */
    g_lf = motor_pwm_init(PWM_LF, PWM_FREQ, PWM_DUTY_MIN, PWM_DUTY_MAX);
    g_lb = motor_pwm_init(PWM_LB, PWM_FREQ, PWM_DUTY_MIN, PWM_DUTY_MAX);
    g_rf = motor_pwm_init(PWM_RF, PWM_FREQ, PWM_DUTY_MIN, PWM_DUTY_MAX);
    g_rb = motor_pwm_init(PWM_RB, PWM_FREQ, PWM_DUTY_MIN, PWM_DUTY_MAX);
}
