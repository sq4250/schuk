#include "pilot.h"
#include "balance.h"
#include "turn.h"
#include "device_manager.h"
#include "state.h"
#include "utils.h"

#define PILOT_BASE_DUTY (550.0f)

static motor_obj_t *motor_lf_obj = NULL;
static motor_obj_t *motor_lb_obj = NULL;
static motor_obj_t *motor_rf_obj = NULL;
static motor_obj_t *motor_rb_obj = NULL;
static uint8 pilot_on = 0U;
static float pilot_adjust_limit = 0.0f;

void pilot_init(void) {
    motor_obj_t *motors[4];
    uint8 i;

    balance_init();
    turn_init();

    device_handle_t *lf = device_get(DEVICE_MOTOR_LF);
    device_handle_t *lb = device_get(DEVICE_MOTOR_LB);
    device_handle_t *rf = device_get(DEVICE_MOTOR_RF);
    device_handle_t *rb = device_get(DEVICE_MOTOR_RB);

    if (lf && lf->type == DEVICE_MOTOR_LF) motor_lf_obj = (motor_obj_t*)lf->device;
    if (lb && lb->type == DEVICE_MOTOR_LB) motor_lb_obj = (motor_obj_t*)lb->device;
    if (rf && rf->type == DEVICE_MOTOR_RF) motor_rf_obj = (motor_obj_t*)rf->device;
    if (rb && rb->type == DEVICE_MOTOR_RB) motor_rb_obj = (motor_obj_t*)rb->device;

    motors[0] = motor_lf_obj;
    motors[1] = motor_lb_obj;
    motors[2] = motor_rf_obj;
    motors[3] = motor_rb_obj;

    pilot_adjust_limit = 0.0f;
    for (i = 0U; i < 4U; ++i)
    {
        float down_room;
        float up_room;
        float motor_limit;

        if (motors[i] == NULL)
        {
            continue;
        }

        down_room = PILOT_BASE_DUTY - (float)motors[i]->min_duty;
        up_room = (float)motors[i]->max_duty - PILOT_BASE_DUTY;
        motor_limit = (down_room < up_room) ? down_room : up_room;

        if (motor_limit < 0.0f)
        {
            motor_limit = 0.0f;
        }

        if (pilot_adjust_limit == 0.0f || motor_limit < pilot_adjust_limit)
        {
            pilot_adjust_limit = motor_limit;
        }
    }

    pilot_on = state_get_flag();
}

void pilot_control_loop(void) {
    float pitch_out;
    float roll_out;
    float turn_out;
    int32 lf_duty;
    int32 lb_duty;
    int32 rf_duty;
    int32 rb_duty;

    if (!state_get_flag())
    {
        if (pilot_on)
        {
            balance_reset();
            turn_reset();
            pilot_on = 0U;
        }

        if (motor_lf_obj) motor_set_duty(motor_lf_obj, 0);
        if (motor_lb_obj) motor_set_duty(motor_lb_obj, 0);
        if (motor_rf_obj) motor_set_duty(motor_rf_obj, 0);
        if (motor_rb_obj) motor_set_duty(motor_rb_obj, 0);
        return;
    }

    if (!pilot_on)
    {
        balance_reset();
        turn_reset();
        pilot_on = 1U;
    }

    balance_control_loop();
    turn_control_loop();

    pitch_out = balance_get_pitch_output();
    roll_out = balance_get_roll_output();
    turn_out = turn_get_output();

    normalize_3f_by_sum_limit(&pitch_out, &roll_out, &turn_out, pilot_adjust_limit);

    lf_duty = (int32)(PILOT_BASE_DUTY - pitch_out + roll_out + turn_out);
    lb_duty = (int32)(PILOT_BASE_DUTY + pitch_out + roll_out - turn_out);
    rf_duty = (int32)(PILOT_BASE_DUTY - pitch_out - roll_out - turn_out);
    rb_duty = (int32)(PILOT_BASE_DUTY + pitch_out - roll_out + turn_out);

    if (motor_lf_obj) motor_set_duty(motor_lf_obj, lf_duty);
    if (motor_lb_obj) motor_set_duty(motor_lb_obj, lb_duty);
    if (motor_rf_obj) motor_set_duty(motor_rf_obj, rf_duty);
    if (motor_rb_obj) motor_set_duty(motor_rb_obj, rb_duty);
}
