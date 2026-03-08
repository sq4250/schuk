#include "test.h"
#include "attitude.h"
#include "device_manager.h"
#include "imu.h"
#include "init.h"
#include "zf_driver_delay.h"

void test_system()
{
    device_handle_t *lf = device_get(DEVICE_MOTOR_LF);
    device_handle_t *lb = device_get(DEVICE_MOTOR_LB);
    device_handle_t *rf = device_get(DEVICE_MOTOR_RF);
    device_handle_t *rb = device_get(DEVICE_MOTOR_RB);

    motor_obj_t *motor_lf =
        (lf && lf->type == DEVICE_MOTOR_LF) ? (motor_obj_t *)lf->device : NULL;
    motor_obj_t *motor_lb =
        (lb && lb->type == DEVICE_MOTOR_LB) ? (motor_obj_t *)lb->device : NULL;
    motor_obj_t *motor_rf =
        (rf && rf->type == DEVICE_MOTOR_RF) ? (motor_obj_t *)rf->device : NULL;
    motor_obj_t *motor_rb =
        (rb && rb->type == DEVICE_MOTOR_RB) ? (motor_obj_t *)rb->device : NULL;

    if (motor_lf)
        motor_set_duty(motor_lf, 500);
    if (motor_lb)
        motor_set_duty(motor_lb, 500);
    if (motor_rf)
        motor_set_duty(motor_rf, 500);
    if (motor_rb)
        motor_set_duty(motor_rb, 500);

    system_delay_ms(3000);

    if (motor_lf)
        motor_set_duty(motor_lf, 600);
    if (motor_lb)
        motor_set_duty(motor_lb, 600);
    if (motor_rf)
        motor_set_duty(motor_rf, 600);
    if (motor_rb)
        motor_set_duty(motor_rb, 600);
}