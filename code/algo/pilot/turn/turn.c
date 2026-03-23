#include "turn.h"
#include "attitude.h"
#include "imu.h"
#include "device_manager.h"
#include <math.h>

static turn_controller_t turn_controller;

void turn_init(void)
{
    filter_lp1_init(&turn_controller.turn_gyro_lpf, 0.3f);
    filter_lp1_init(&turn_controller.turn_gyro_d_err_lpf, 0.2f);
    filter_lp1_init(&turn_controller.turn_angle_d_lpf, 0.3f);
}

void turn_reset(void)
{
    pid_reset(&turn_controller.turn_gyro_controller);
    pid_reset(&turn_controller.turn_angle_controller);

    turn_controller.target_gyro = 0.0f;
    turn_controller.target_angle = 0.0f;

    turn_controller.actual_gyro = 0.0f;
    turn_controller.actual_angle = 0.0f;

    turn_controller.output_gyro = 0.0f;

    turn_controller.turn_gyro_lpf.last_out = 0.0f;
    turn_controller.turn_gyro_d_err_lpf.last_out = 0.0f;
    turn_controller.turn_angle_d_lpf.last_out = 0.0f;
}

void turn_control_loop(void)
{
    static uint16 tick_angle = 0;
    static uint16 tick_gyro = 0;

    // 角度环
    if (++tick_angle >= turn_controller.turn_angle_controller.param.period
        || turn_controller.turn_angle_controller.param.period == 0)
    {
        float err_angle;
        float raw_gyro;
        float d_err_angle;
        imu_data_t imu_data;
        float yaw_angle;

        tick_angle = 0;

        imu_data = attitude_get_imu_data();
        yaw_angle = attitude_get_yaw();

        turn_controller.actual_angle = yaw_angle;
        err_angle = turn_controller.target_angle - turn_controller.actual_angle;

        raw_gyro = imu_data.gyro_z;
        d_err_angle = filter_lp1_calc(&turn_controller.turn_angle_d_lpf, raw_gyro);

        turn_controller.target_gyro = pid_calculate(&turn_controller.turn_angle_controller, err_angle, d_err_angle);
        pid_anti_windup(&turn_controller.turn_angle_controller);
    }

    // 角速度环
    if (++tick_gyro >= turn_controller.turn_gyro_controller.param.period
        || turn_controller.turn_gyro_controller.param.period == 0)
    {
        float raw_gyro;
        float err_gyro;
        float raw_d_err;
        float d_err_gyro;
        imu_data_t imu_data;

        tick_gyro = 0;

        imu_data = attitude_get_imu_data();

        raw_gyro = imu_data.gyro_z;
        turn_controller.actual_gyro = filter_lp1_calc(&turn_controller.turn_gyro_lpf, raw_gyro);

        err_gyro = turn_controller.target_gyro - turn_controller.actual_gyro;
        raw_d_err = err_gyro - turn_controller.turn_gyro_controller.last_error;
        d_err_gyro = filter_lp1_calc(&turn_controller.turn_gyro_d_err_lpf, raw_d_err);

        turn_controller.output_gyro = pid_calculate(&turn_controller.turn_gyro_controller, err_gyro, d_err_gyro);
        pid_anti_windup(&turn_controller.turn_gyro_controller);
    }
}

float turn_get_output(void)
{
    return turn_controller.output_gyro;
}

void turn_set_target(float target_angle, float target_gyro)
{
    turn_controller.target_angle = target_angle;
    turn_controller.target_gyro = target_gyro;
}

void turn_set_angle_pid(const pid_param_t *param)
{
    if (param == NULL)
    {
        return;
    }

    turn_controller.turn_angle_controller.param = *param;
}

void turn_set_gyro_pid(const pid_param_t *param)
{
    if (param == NULL)
    {
        return;
    }

    turn_controller.turn_gyro_controller.param = *param;
}

volatile pid_param_t *turn_get_angle_pid(void)
{
    return &turn_controller.turn_angle_controller.param;
}

volatile pid_param_t *turn_get_gyro_pid(void)
{
    return &turn_controller.turn_gyro_controller.param;
}
