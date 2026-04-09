#include "pilot.h"
#include "balance.h"
#include "turn.h"
#include "height.h"
#include "device_manager.h"
#include "state.h"
#include "utils.h"

#define PILOT_DEFAULT_DISARM_DUTY (500.0f)
#define PILOT_HOVER_DUTY_H600_MM  (600.0f)
#define PILOT_HOVER_DUTY_H1100_MM (1100.0f)
#define PILOT_HOVER_DUTY_AT_600   (720.0f)
#define PILOT_HOVER_DUTY_AT_1100  (730.0f)

typedef struct
{
    motor_obj_t *motor_lf_obj;
    motor_obj_t *motor_lb_obj;
    motor_obj_t *motor_rf_obj;
    motor_obj_t *motor_rb_obj;
    pilot_config_t config;
    uint8 pilot_on;
} pilot_controller_t;

static pilot_controller_t pilot_controller = {
    .motor_lf_obj = NULL,
    .motor_lb_obj = NULL,
    .motor_rf_obj = NULL,
    .motor_rb_obj = NULL,
    .config = {
        .hover_duty = PILOT_DEFAULT_DISARM_DUTY,
        .disarm_duty = PILOT_DEFAULT_DISARM_DUTY,
    },
    .pilot_on = 0U,
};

static void pilot_apply_control(float pitch_out, float roll_out, float turn_out, float base_vel, float height_out);
static float pilot_get_hover_duty(float target_height_mm);

static float pilot_get_redundancy(const motor_obj_t *motor, float common_duty)
{
    float down_room;
    float up_room;
    float motor_limit;

    if (motor == NULL)
    {
        return -1.0f;
    }

    down_room = common_duty - (float)motor->min_duty;
    up_room = (float)motor->max_duty - common_duty;
    motor_limit = (down_room < up_room) ? down_room : up_room;

    if (motor_limit < 0.0f)
    {
        motor_limit = 0.0f;
    }

    return motor_limit;
}

static float pilot_get_adjust_limit(float common_duty)
{
    motor_obj_t *motors[4];
    uint8 i;
    float motor_limit;
    float adjust_limit;

    motors[0] = pilot_controller.motor_lf_obj;
    motors[1] = pilot_controller.motor_lb_obj;
    motors[2] = pilot_controller.motor_rf_obj;
    motors[3] = pilot_controller.motor_rb_obj;

    adjust_limit = 0.0f;
    for (i = 0U; i < 4U; ++i)
    {
        motor_limit = pilot_get_redundancy(motors[i], common_duty);

        if (motor_limit < 0.0f)
        {
            continue;
        }

        if ((adjust_limit == 0.0f) || (motor_limit < adjust_limit))
        {
            adjust_limit = motor_limit;
        }
    }

    return adjust_limit;
}

static float pilot_get_hover_duty(float target_height_mm)
{
    float ratio;

    if (target_height_mm <= PILOT_HOVER_DUTY_H600_MM)
    {
        return PILOT_HOVER_DUTY_AT_600;
    }

    if (target_height_mm >= PILOT_HOVER_DUTY_H1100_MM)
    {
        return PILOT_HOVER_DUTY_AT_1100;
    }

    ratio = (target_height_mm - PILOT_HOVER_DUTY_H600_MM) /
            (PILOT_HOVER_DUTY_H1100_MM - PILOT_HOVER_DUTY_H600_MM);

    return PILOT_HOVER_DUTY_AT_600 + ratio * (PILOT_HOVER_DUTY_AT_1100 - PILOT_HOVER_DUTY_AT_600);
}

static void pilot_apply_control(float pitch_out, float roll_out, float turn_out, float base_vel, float height_out)
{
    int32 lf_duty;
    int32 lb_duty;
    int32 rf_duty;
    int32 rb_duty;

    // 在此基础上加高度环，要保留base_vel，这是飞机自重基油门。
    lf_duty = (int32)(base_vel + height_out - pitch_out + roll_out + turn_out);
    lb_duty = (int32)(base_vel + height_out + pitch_out + roll_out - turn_out);
    rf_duty = (int32)(base_vel + height_out - pitch_out - roll_out - turn_out);
    rb_duty = (int32)(base_vel + height_out + pitch_out - roll_out + turn_out);

    if (pilot_controller.motor_lf_obj != NULL)
    {
        motor_set_duty(pilot_controller.motor_lf_obj, lf_duty);
    }

    if (pilot_controller.motor_lb_obj != NULL)
    {
        motor_set_duty(pilot_controller.motor_lb_obj, lb_duty);
    }

    if (pilot_controller.motor_rf_obj != NULL)
    {
        motor_set_duty(pilot_controller.motor_rf_obj, rf_duty);
    }

    if (pilot_controller.motor_rb_obj != NULL)
    {
        motor_set_duty(pilot_controller.motor_rb_obj, rb_duty);
    }
}

void pilot_init(void)
{
    balance_init();
    turn_init();
    height_init();

    {
        device_handle_t *handle;

        handle = device_get(DEVICE_MOTOR_LF);
        pilot_controller.motor_lf_obj =
            ((handle != NULL) && (handle->type == DEVICE_MOTOR_LF)) ? (motor_obj_t *)handle->device : NULL;

        handle = device_get(DEVICE_MOTOR_LB);
        pilot_controller.motor_lb_obj =
            ((handle != NULL) && (handle->type == DEVICE_MOTOR_LB)) ? (motor_obj_t *)handle->device : NULL;

        handle = device_get(DEVICE_MOTOR_RF);
        pilot_controller.motor_rf_obj =
            ((handle != NULL) && (handle->type == DEVICE_MOTOR_RF)) ? (motor_obj_t *)handle->device : NULL;

        handle = device_get(DEVICE_MOTOR_RB);
        pilot_controller.motor_rb_obj =
            ((handle != NULL) && (handle->type == DEVICE_MOTOR_RB)) ? (motor_obj_t *)handle->device : NULL;
    }
    pilot_controller.pilot_on = state_get_flag();
}

void pilot_control_loop(void)
{
    uint8 pilot_enabled;
    float pitch_out;
    float roll_out;
    float turn_out;
    float height_out;
    float common_duty;
    float adjust_limit;
    float remaining_limit;
    float hover_duty;

    pilot_enabled = state_get_flag();
    if (!pilot_enabled)
    {
        if (pilot_controller.pilot_on)
        {
            balance_reset();
            turn_reset();
            height_reset();
            pilot_controller.pilot_on = 0U;
        }

        pilot_apply_control(0.0f, 0.0f, 0.0f, pilot_controller.config.disarm_duty, 0.0f);
        return;
    }

    if (!pilot_controller.pilot_on)
    {
        balance_reset();
        turn_reset();
        height_reset();
        pilot_controller.pilot_on = 1U;
    }

    balance_control_loop();
    turn_control_loop();
    height_control_loop();

    pitch_out = balance_get_pitch_output();
    roll_out = balance_get_roll_output();
    turn_out = turn_get_output();
    height_out = height_get_throttle_output();
    hover_duty = pilot_get_hover_duty(height_get_target());
    common_duty = hover_duty + height_out;
    adjust_limit = pilot_get_adjust_limit(common_duty);

    if (adjust_limit > 0.0f)
    {
        normalize_2f(&pitch_out, &roll_out, adjust_limit);
        remaining_limit = adjust_limit - (ABS(pitch_out) + ABS(roll_out));
        if (remaining_limit < 0.0f)
        {
            remaining_limit = 0.0f;
        }
    }
    else
    {
        pitch_out = 0.0f;
        roll_out = 0.0f;
        remaining_limit = 0.0f;
    }

    if (remaining_limit > 0.0f)
    {
        CLAMP(turn_out, -remaining_limit, remaining_limit);
    }
    else
    {
        turn_out = 0.0f;
    }

    pilot_apply_control(pitch_out, roll_out, turn_out, hover_duty, height_out);
}

void pilot_set_hover_duty(float hover_duty)
{
    (void)hover_duty;
}