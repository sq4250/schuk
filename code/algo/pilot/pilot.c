#include "pilot.h"
#include "balance.h"
#include "turn.h"
#include "device_manager.h"

// 电机句柄缓存
static motor_obj_t *motor_lf_obj = NULL;
static motor_obj_t *motor_lb_obj = NULL;
static motor_obj_t *motor_rf_obj = NULL;
static motor_obj_t *motor_rb_obj = NULL;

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
}

void pilot_control_loop(void) {
    balance_control_loop();
    turn_control_loop();
    
    float pitch_out = balance_get_pitch_output();
    float roll_out  = balance_get_roll_output();
    float turn_out  = turn_get_output();

    float lf_target = pitch_out + roll_out + turn_out;
    float lb_target = pitch_out + roll_out - turn_out;
    float rf_target = pitch_out - roll_out - turn_out;
    float rb_target = pitch_out - roll_out + turn_out;
    
    if (motor_lf_obj) motor_set_duty(motor_lf_obj, (int32)lf_target);
    if (motor_lb_obj) motor_set_duty(motor_lb_obj, (int32)lb_target);
    if (motor_rf_obj) motor_set_duty(motor_rf_obj, (int32)rf_target);
    if (motor_rb_obj) motor_set_duty(motor_rb_obj, (int32)rb_target);
}
