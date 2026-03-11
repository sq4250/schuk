#include "pilot.h"
#include "balance.h"
#include "turn.h"
#include "device_manager.h"
#include "state.h"

static motor_obj_t *motor_lf_obj = NULL;
static motor_obj_t *motor_lb_obj = NULL;
static motor_obj_t *motor_rf_obj = NULL;
static motor_obj_t *motor_rb_obj = NULL;
static uint8 pilot_on = 0U;

static void motors_set(int32 lf, int32 lb, int32 rf, int32 rb)
{
    if (motor_lf_obj) motor_set_duty(motor_lf_obj, lf);
    if (motor_lb_obj) motor_set_duty(motor_lb_obj, lb);
    if (motor_rf_obj) motor_set_duty(motor_rf_obj, rf);
    if (motor_rb_obj) motor_set_duty(motor_rb_obj, rb);
}

static void ctrl_reset(void)
{
    balance_reset();
    turn_reset();
}

void pilot_init(void) {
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

    pilot_on = state_get_flag();
}

void pilot_control_loop(void) {
    float pitch_out;
    float roll_out;
    float turn_out;

    if (!state_get_flag())
    {
        if (pilot_on)
        {
            ctrl_reset();
            pilot_on = 0U;
        }
        motors_set(0, 0, 0, 0);
        return;
    }

    if (!pilot_on)
    {
        ctrl_reset();
        pilot_on = 1U;
    }

    balance_control_loop();
    turn_control_loop();

    pitch_out = balance_get_pitch_output();
    roll_out = balance_get_roll_output();
    turn_out = turn_get_output();

    // 基础速度550
    motors_set((int32)(550 + pitch_out + roll_out + turn_out),
               (int32)(550 + pitch_out + roll_out - turn_out),
               (int32)(550 + pitch_out - roll_out - turn_out),
               (int32)(550 + pitch_out - roll_out + turn_out)); 
}
