#include "balance.h"
#include "attitude.h"
#include "image_process.h"
#include <math.h>
#include <stdio.h>

static volatile balance_controller_t balance_controller;

void balance_init(void)
{
    filter_lp1_init(&balance_controller.pitch_gyro_lpf, 0.9f);
    filter_lp1_init(&balance_controller.roll_gyro_lpf, 0.9f);
    filter_lp1_init(&balance_controller.pitch_gyro_d_err_lpf, 0.1f);
    filter_lp1_init(&balance_controller.roll_gyro_d_err_lpf, 0.1f);
    filter_lp1_init(&balance_controller.pitch_angle_d_lpf, 0.1f);
    filter_lp1_init(&balance_controller.roll_angle_d_lpf, 0.1f);
    filter_lp1_init(&balance_controller.pitch_speed_lpf, 0.8f);
    filter_lp1_init(&balance_controller.roll_speed_lpf, 0.8f);
    filter_lp1_init(&balance_controller.pitch_speed_d_err_lpf, 0.2f);
    filter_lp1_init(&balance_controller.roll_speed_d_err_lpf, 0.2f);
}

void balance_reset(void)
{
    pid_reset(&balance_controller.pitch_angle_controller);
    pid_reset(&balance_controller.pitch_gyro_controller);
    pid_reset(&balance_controller.roll_angle_controller);
    pid_reset(&balance_controller.roll_gyro_controller);
    pid_reset(&balance_controller.pitch_speed_controller);
    pid_reset(&balance_controller.roll_speed_controller);

    balance_controller.target_pitch_gyro = 0.0f;
    balance_controller.target_roll_gyro = 0.0f;
    balance_controller.target_pitch_angle = 0.0f;
    balance_controller.target_roll_angle = 0.0f;
    balance_controller.target_pitch_speed = 0.0f;
    balance_controller.target_roll_speed = 0.0f;

    balance_controller.actual_pitch_gyro = 0.0f;
    balance_controller.actual_roll_gyro = 0.0f;
    balance_controller.actual_pitch_angle = 0.0f;
    balance_controller.actual_roll_angle = 0.0f;
    balance_controller.actual_pitch_speed = 0.0f;
    balance_controller.actual_roll_speed = 0.0f;

    balance_controller.output_pitch_gyro = 0.0f;
    balance_controller.output_roll_gyro = 0.0f;
    balance_controller.output_pitch_speed_angle = 0.0f;
    balance_controller.output_roll_speed_angle = 0.0f;
    balance_controller.err_pitch_speed = 0.0f;
    balance_controller.err_roll_speed = 0.0f;

    balance_controller.pitch_gyro_lpf.last_out = 0.0f;
    balance_controller.roll_gyro_lpf.last_out = 0.0f;
    balance_controller.pitch_gyro_d_err_lpf.last_out = 0.0f;
    balance_controller.roll_gyro_d_err_lpf.last_out = 0.0f;
    balance_controller.pitch_angle_d_lpf.last_out = 0.0f;
    balance_controller.roll_angle_d_lpf.last_out = 0.0f;
    balance_controller.pitch_speed_lpf.last_out = 0.0f;
    balance_controller.roll_speed_lpf.last_out = 0.0f;
    balance_controller.pitch_speed_d_err_lpf.last_out = 0.0f;
    balance_controller.roll_speed_d_err_lpf.last_out = 0.0f;
}

void balance_control_loop(void)
{
    static uint16 tick_pitch_gyro = 0;
    static uint16 tick_roll_gyro = 0;
    static uint16 tick_pitch_angle = 0;
    static uint16 tick_roll_angle = 0;
    static uint16 tick_pitch_speed = 0;
    static uint16 tick_roll_speed = 0;

    if (++tick_pitch_speed >= balance_controller.pitch_speed_controller.param.period
        || balance_controller.pitch_speed_controller.param.period == 0)
    {
        float raw_d_err;
        float d_err_speed;
        RegionInfo region_info;
        uint32 image_region_seq;
        bool region_info_valid;

        tick_pitch_speed = 0;

        region_info_valid = shared_image_region_read(&region_info, &image_region_seq) && region_info.found;

        if (region_info_valid)
        {
            balance_controller.actual_pitch_speed =
                filter_lp1_calc(&balance_controller.pitch_speed_lpf, (float)region_info.offset_x);
        }
        else
        {
            balance_controller.actual_pitch_speed =
                filter_lp1_calc(&balance_controller.pitch_speed_lpf, 0.0f);
        }
        
        balance_controller.err_pitch_speed = balance_controller.target_pitch_speed - balance_controller.actual_pitch_speed;
        raw_d_err = balance_controller.err_pitch_speed - balance_controller.pitch_speed_controller.last_error;
        d_err_speed = filter_lp1_calc(&balance_controller.pitch_speed_d_err_lpf, raw_d_err);

        balance_controller.output_pitch_speed_angle =
        pid_calculate(&balance_controller.pitch_speed_controller, balance_controller.err_pitch_speed, d_err_speed);
        
        // printf("%.2f, %.2f\n", balance_controller.actual_pitch_speed, balance_controller.output_pitch_speed_angle);
            
        pid_anti_windup(&balance_controller.pitch_speed_controller);
    }

    if (++tick_pitch_angle >= balance_controller.pitch_angle_controller.param.period
        || balance_controller.pitch_angle_controller.param.period == 0)
    {
        float effective_target_pitch_angle;
        float err_angle;
        float raw_gyro;
        float d_err_angle;
        float pitch_angle;
        imu_data_t imu_data;

        tick_pitch_angle = 0;

        pitch_angle = attitude_get_pitch();
        imu_data = attitude_get_imu_data();

        balance_controller.actual_pitch_angle = pitch_angle;
        effective_target_pitch_angle = balance_controller.target_pitch_angle
                                     + balance_controller.output_pitch_speed_angle;
        err_angle = effective_target_pitch_angle - balance_controller.actual_pitch_angle;

        raw_gyro = imu_data.gyro_y;
        d_err_angle = filter_lp1_calc(&balance_controller.pitch_angle_d_lpf, raw_gyro);

        balance_controller.target_pitch_gyro =
            pid_calculate(&balance_controller.pitch_angle_controller, err_angle, d_err_angle);
    }

    if (++tick_pitch_gyro >= balance_controller.pitch_gyro_controller.param.period
        || balance_controller.pitch_gyro_controller.param.period == 0)
    {
        float raw_gyro;
        float err_gyro;
        float raw_d_err;
        float d_err_gyro;
        imu_data_t imu_data;

        tick_pitch_gyro = 0;

        imu_data = attitude_get_imu_data();

        raw_gyro = imu_data.gyro_y;
        balance_controller.actual_pitch_gyro =
            filter_lp1_calc(&balance_controller.pitch_gyro_lpf, raw_gyro);

        err_gyro = balance_controller.target_pitch_gyro - balance_controller.actual_pitch_gyro;
        raw_d_err = err_gyro - balance_controller.pitch_gyro_controller.last_error;
        d_err_gyro = filter_lp1_calc(&balance_controller.pitch_gyro_d_err_lpf, raw_d_err);

        balance_controller.output_pitch_gyro =
            pid_calculate(&balance_controller.pitch_gyro_controller, err_gyro, d_err_gyro);
        pid_anti_windup(&balance_controller.pitch_gyro_controller);
    }

    if (++tick_roll_speed >= balance_controller.roll_speed_controller.param.period
        || balance_controller.roll_speed_controller.param.period == 0)
    {
        float raw_d_err;
        float d_err_speed;
        RegionInfo region_info;
        uint32 image_region_seq;
        bool region_info_valid;

        tick_roll_speed = 0;

        region_info_valid = shared_image_region_read(&region_info, &image_region_seq) && region_info.found;

        if (region_info_valid)
        {
            balance_controller.actual_roll_speed =
                filter_lp1_calc(&balance_controller.roll_speed_lpf, (float)region_info.offset_y);
        }
        else
        {
            balance_controller.actual_roll_speed =
                filter_lp1_calc(&balance_controller.roll_speed_lpf, 0.0f);
        }

        balance_controller.err_roll_speed = balance_controller.target_roll_speed - balance_controller.actual_roll_speed;
        raw_d_err = balance_controller.err_roll_speed - balance_controller.roll_speed_controller.last_error;
        d_err_speed = filter_lp1_calc(&balance_controller.roll_speed_d_err_lpf, raw_d_err);

        balance_controller.output_roll_speed_angle =
            pid_calculate(&balance_controller.roll_speed_controller, balance_controller.err_roll_speed, d_err_speed);
        pid_anti_windup(&balance_controller.roll_speed_controller);
    }

    if (++tick_roll_angle >= balance_controller.roll_angle_controller.param.period
        || balance_controller.roll_angle_controller.param.period == 0)
    {
        float effective_target_roll_angle;
        float err_angle;
        float raw_gyro;
        float d_err_angle;
        float roll_angle;
        imu_data_t imu_data;

        tick_roll_angle = 0;

        roll_angle = attitude_get_roll();
        imu_data = attitude_get_imu_data();

        balance_controller.actual_roll_angle = roll_angle;
        effective_target_roll_angle = balance_controller.target_roll_angle
                                    + balance_controller.output_roll_speed_angle;
        err_angle = effective_target_roll_angle - balance_controller.actual_roll_angle;

        raw_gyro = imu_data.gyro_x;
        d_err_angle = filter_lp1_calc(&balance_controller.roll_angle_d_lpf, raw_gyro);

        balance_controller.target_roll_gyro =
            pid_calculate(&balance_controller.roll_angle_controller, err_angle, d_err_angle);
    }

    if (++tick_roll_gyro >= balance_controller.roll_gyro_controller.param.period
        || balance_controller.roll_gyro_controller.param.period == 0)
    {
        float raw_gyro;
        float err_gyro;
        float raw_d_err;
        float d_err_gyro;
        imu_data_t imu_data;

        tick_roll_gyro = 0;

        imu_data = attitude_get_imu_data();

        raw_gyro = imu_data.gyro_x;
        balance_controller.actual_roll_gyro =
            filter_lp1_calc(&balance_controller.roll_gyro_lpf, raw_gyro);

        err_gyro = balance_controller.target_roll_gyro - balance_controller.actual_roll_gyro;
        raw_d_err = err_gyro - balance_controller.roll_gyro_controller.last_error;
        d_err_gyro = filter_lp1_calc(&balance_controller.roll_gyro_d_err_lpf, raw_d_err);

        balance_controller.output_roll_gyro =
            pid_calculate(&balance_controller.roll_gyro_controller, err_gyro, d_err_gyro);
        pid_anti_windup(&balance_controller.roll_gyro_controller);
    }
}

float balance_get_pitch_output(void)
{
    return balance_controller.output_pitch_gyro;
}

float balance_get_roll_output(void)
{
    return balance_controller.output_roll_gyro;
}

float balance_get_pitch_speed_output(void)
{
    return balance_controller.output_pitch_speed_angle;
}

float balance_get_roll_speed_output(void)
{
    return balance_controller.output_roll_speed_angle;
}

float balance_get_pitch_speed_actual(void)
{
    return balance_controller.actual_pitch_speed;
}

float balance_get_roll_speed_actual(void)
{
    return balance_controller.actual_roll_speed;
}

void balance_set_target(float target_pitch, float target_roll)
{
    balance_controller.target_pitch_angle = target_pitch;
    balance_controller.target_roll_angle = target_roll;
}

void balance_set_pitch_speed_target(float target_pitch_speed)
{
    balance_controller.target_pitch_speed = target_pitch_speed;
}

void balance_set_roll_speed_target(float target_roll_speed)
{
    balance_controller.target_roll_speed = target_roll_speed;
}

void balance_set_speed_target(float target_pitch_speed, float target_roll_speed)
{
    balance_controller.target_pitch_speed = target_pitch_speed;
    balance_controller.target_roll_speed = target_roll_speed;
}

float balance_get_pitch_speed_target(void)
{
    return balance_controller.target_pitch_speed;
}

float balance_get_roll_speed_target(void)
{
    return balance_controller.target_roll_speed;
}

void balance_set_pitch_angle_pid(const pid_param_t *param)
{
    if (param == NULL)
    {
        return;
    }

    balance_controller.pitch_angle_controller.param = *param;
}

void balance_set_pitch_gyro_pid(const pid_param_t *param)
{
    if (param == NULL)
    {
        return;
    }

    balance_controller.pitch_gyro_controller.param = *param;
}

void balance_set_roll_angle_pid(const pid_param_t *param)
{
    if (param == NULL)
    {
        return;
    }

    balance_controller.roll_angle_controller.param = *param;
}

void balance_set_roll_gyro_pid(const pid_param_t *param)
{
    if (param == NULL)
    {
        return;
    }

    balance_controller.roll_gyro_controller.param = *param;
}

void balance_set_pitch_speed_pid(const pid_param_t *param)
{
    if (param == NULL)
    {
        return;
    }

    balance_controller.pitch_speed_controller.param = *param;
}

void balance_set_roll_speed_pid(const pid_param_t *param)
{
    if (param == NULL)
    {
        return;
    }

    balance_controller.roll_speed_controller.param = *param;
}

volatile pid_param_t *balance_get_pitch_angle_pid(void)
{
    return &balance_controller.pitch_angle_controller.param;
}

volatile pid_param_t *balance_get_pitch_gyro_pid(void)
{
    return &balance_controller.pitch_gyro_controller.param;
}

volatile pid_param_t *balance_get_roll_angle_pid(void)
{
    return &balance_controller.roll_angle_controller.param;
}

volatile pid_param_t *balance_get_roll_gyro_pid(void)
{
    return &balance_controller.roll_gyro_controller.param;
}

volatile pid_param_t *balance_get_pitch_speed_pid(void)
{
    return &balance_controller.pitch_speed_controller.param;
}

volatile pid_param_t *balance_get_roll_speed_pid(void)
{
    return &balance_controller.roll_speed_controller.param;
}
