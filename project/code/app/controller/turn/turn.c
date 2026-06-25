#include "turn.h"
#include "hal/imu/hal_imu.h"
#include "core/attitude/attitude.h"
#include "config.h"
#include <math.h>
#include <string.h>

typedef struct {
    pid_t turn_gyro_controller, turn_angle_controller;
    float target_gyro, target_angle;
    float actual_gyro, actual_angle;
    float output_gyro;
    filter_bw2_t turn_gyro_bw2, turn_gyro_d_err_bw2, turn_angle_d_bw2;
} turn_controller_t;

static turn_controller_t turn_controller;

void turn_init(void)
{
    static const pid_param_t angle_pid = {TURN_ANGLE_PID_KP, TURN_ANGLE_PID_KI, TURN_ANGLE_PID_KD, TURN_ANGLE_PERIOD};
    static const pid_param_t gyro_pid  = {TURN_GYRO_PID_KP,  TURN_GYRO_PID_KI,  TURN_GYRO_PID_KD,  TURN_GYRO_PERIOD};

    pid_init(&turn_controller.turn_angle_controller, &angle_pid);
    pid_init(&turn_controller.turn_gyro_controller,  &gyro_pid);

    float fs_angle = 1000.0f / TURN_ANGLE_PERIOD;
    float fs_gyro  = 1000.0f / TURN_GYRO_PERIOD;

    filter_bw2_init(&turn_controller.turn_gyro_bw2,       fs_gyro,  TURN_GYRO_BW2_FC);
    filter_bw2_init(&turn_controller.turn_gyro_d_err_bw2, fs_gyro,  TURN_GYRO_D_ERR_BW2_FC);
    filter_bw2_init(&turn_controller.turn_angle_d_bw2,    fs_angle, TURN_ANGLE_D_BW2_FC);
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

    memset(&turn_controller.turn_gyro_bw2,       0, sizeof(filter_bw2_t));
    memset(&turn_controller.turn_gyro_d_err_bw2, 0, sizeof(filter_bw2_t));
    memset(&turn_controller.turn_angle_d_bw2,    0, sizeof(filter_bw2_t));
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
        float d_err_angle = filter_bw2_calc(&turn_controller.turn_angle_d_bw2, imu.gyro_z);

        turn_controller.target_gyro = pid_calculate(
            &turn_controller.turn_angle_controller, err_angle, d_err_angle);
    }

    if (++tick_gyro >= turn_controller.turn_gyro_controller.param.period
        || turn_controller.turn_gyro_controller.param.period == 0)
    {
        tick_gyro = 0;

        imu_data_t imu = hal_imu_read();
        turn_controller.actual_gyro = filter_bw2_calc(
            &turn_controller.turn_gyro_bw2, imu.gyro_z);

        float err_gyro   = turn_controller.target_gyro - turn_controller.actual_gyro;
        float raw_d_err  = err_gyro - turn_controller.turn_gyro_controller.last_error;
        float d_err_gyro = filter_bw2_calc(&turn_controller.turn_gyro_d_err_bw2, raw_d_err);

        turn_controller.output_gyro = pid_calculate(
            &turn_controller.turn_gyro_controller, err_gyro, d_err_gyro);
    }
}

float turn_get_output(void) { return turn_controller.output_gyro; }

void turn_set_target(float yaw_rate) {
    turn_controller.target_gyro = yaw_rate;
}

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
