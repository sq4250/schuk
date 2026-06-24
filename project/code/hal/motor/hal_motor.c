#include "hal_motor.h"
#include "hal_tick.h"
#include "zf_driver_pwm.h"

/* ── 常量 ── */
#define MOTOR_PWM_FREQ   50
#define MOTOR_PULSE_IDLE 500
#define MOTOR_PULSE_MAX  1000
#define MOTOR_ARM_MS     2000

/* ── 通道 → 引脚映射 ── */
static const pwm_channel_enum s_ch[MOTOR_COUNT] = {
    [MOTOR_FR] = TCPWM_CH05_P04_1,
    [MOTOR_BR] = TCPWM_CH04_P04_0,
    [MOTOR_BL] = TCPWM_CH09_P05_0,
    [MOTOR_FL] = TCPWM_CH15_P07_1,
};

/* ── 内部状态 ── */
static uint32  s_arm_tick;
static bool s_armed;
static bool s_init;

/* ── 油门 → PWM 脉宽 (us) ── */
static uint32 throttle_to_pulse(float t)
{
    if (t < 0.0f) t = 0.0f;
    if (t > 1.0f) t = 1.0f;
    return (uint32)(MOTOR_PULSE_IDLE + t * (float)(MOTOR_PULSE_MAX - MOTOR_PULSE_IDLE));
}

/* ── 检查解锁 ── */
static void check_arm(void)
{
    if (!s_armed && (hal_tick_get() - s_arm_tick >= MOTOR_ARM_MS)) {
        s_armed = true;
    }
}

/* ═══════════════════════════════════════════════════════
 *  公开 API
 * ═══════════════════════════════════════════════════════ */

void hal_motor_init(void)
{
    if (s_init) return;
    s_init = true;

    for (int i = 0; i < MOTOR_COUNT; i++) {
        pwm_init(s_ch[i], MOTOR_PWM_FREQ, MOTOR_PULSE_IDLE);
    }
    s_arm_tick = hal_tick_get();
    s_armed = false;
}

void hal_motor_set(motor_t ch, float throttle)
{
    if (ch >= MOTOR_COUNT) return;
    check_arm();
    pwm_set_duty(s_ch[ch], s_armed ? throttle_to_pulse(throttle) : MOTOR_PULSE_IDLE);
}

void hal_motor_set_all(float fr, float br, float bl, float fl)
{
    hal_motor_set(MOTOR_FR, fr);
    hal_motor_set(MOTOR_BR, br);
    hal_motor_set(MOTOR_BL, bl);
    hal_motor_set(MOTOR_FL, fl);
}

void hal_motor_stop(void)
{
    for (int i = 0; i < MOTOR_COUNT; i++) {
        pwm_set_duty(s_ch[i], MOTOR_PULSE_IDLE);
    }
}

bool hal_motor_is_armed(void)
{
    check_arm();
    return s_armed;
}
