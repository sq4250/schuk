#include "turn.h"
#include "hal/imu/hal_imu.h"
#include "core/attitude/attitude.h"
#include "config.h"
#include <math.h>

typedef struct {
    pid_t turn_gyro_controller, turn_angle_controller;
    float target_gyro, target_angle;
    float actual_gyro, actual_angle;
    float output_gyro;
    filter_lp1_t turn_gyro_lpf, turn_gyro_d_err_lpf, turn_angle_d_lpf;
} turn_controller_t;

static turn_controller_t turn_controller;

void turn_init(void)
{
    filter_lp1_init(&turn_controller.turn_gyro_lpf, TURN_GYRO_LPF);
    filter_lp1_init(&turn_controller.turn_gyro_d_err_lpf, TURN_GYRO_D_ERR_LPF);
    filter_lp1_init(&turn_controller.turn_angle_d_lpf, TURN_ANGLE_D_LPF);
}

void turn_reset(void)
{
    pid_reset(&turn_controller.turn_gyro_controller);
    pid_reset(&turn_controller.turn_angle_controller);

    turn_controller.target_gyro   = 0.0f;
    turn_controller.target_angle  = 0.0f;
    turn_controller.actual_gyro   = 0.0f;
    turn_controller.actual_angle  = 0.0f;
    turn_controller.output_gyro   = 0.0f;

    turn_controller.turn_gyro_lpf.last_out      = 0.0f;
    turn_controller.turn_gyro_d_err_lpf.last_out = 0.0f;
    turn_controller.turn_angle_d_lpf.last_out   = 0.0f;
}

void turn_control_loop(void)
{
    static uint16 tick_angle = 0;
    static uint16 tick_gyro  = 0;

    if (++tick_angle >= turn_controller.turn_angle_controller.param.period
        || turn_controller.turn_angle_controller.param.period == 0)
    {
        tick_angle = 0;

        imu_data_t  imu = hal_imu_read();
        attitude_t *att = attitude_get();

        turn_controller.actual_angle = att->yaw;

        float err_angle   = turn_controller.target_angle - turn_controller.actual_angle;
        float d_err_angle = filter_lp1_calc(&turn_controller.turn_angle_d_lpf, imu.gyro_z);

        turn_controller.target_gyro = pid_calculate(
            &turn_controller.turn_angle_controller, err_angle, d_err_angle);
    }

    if (++tick_gyro >= turn_controller.turn_gyro_controller.param.period
        || turn_controller.turn_gyro_controller.param.period == 0)
    {
        tick_gyro = 0;

        imu_data_t imu = hal_imu_read();
        turn_controller.actual_gyro = filter_lp1_calc(
            &turn_controller.turn_gyro_lpf, imu.gyro_z);

        float err_gyro   = turn_controller.target_gyro - turn_controller.actual_gyro;
        float raw_d_err  = err_gyro - turn_controller.turn_gyro_controller.last_error;
        float d_err_gyro = filter_lp1_calc(&turn_controller.turn_gyro_d_err_lpf, raw_d_err);

        turn_controller.output_gyro = pid_calculate(
            &turn_controller.turn_gyro_controller, err_gyro, d_err_gyro);
    }
}

float turn_get_output(void) { return turn_controller.output_gyro; }

void turn_freeze(void)
{
    pid_freeze(&turn_controller.turn_angle_controller);
    pid_freeze(&turn_controller.turn_gyro_controller);
}

void turn_thaw(void)
{
    pid_thaw(&turn_controller.turn_angle_controller);
    pid_thaw(&turn_controller.turn_gyro_controller);
}
