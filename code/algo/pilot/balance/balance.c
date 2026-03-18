#include "balance.h"
#include "attitude.h"
#include <math.h>

static volatile balance_controller_t balance_controller;

static void balance_update_integrate_flag(volatile pid_t *controller)
{
    float output_abs;
    float limit;

    if ((controller == NULL) || (!controller->param.output_limit_flag))
    {
        return;
    }

    output_abs = fabsf(controller->output);
    limit = controller->param.output_max;
    controller->param.integrate_flag = (output_abs < limit * 0.99f) ? 1U : 0U;
}

static bool balance_read_planar_speed(float *pitch_speed_mmps, float *roll_speed_mmps)
{
    if ((pitch_speed_mmps == NULL) || (roll_speed_mmps == NULL))
    {
        return false;
    }

    *pitch_speed_mmps = 0.0f;
    *roll_speed_mmps = 0.0f;

    // TODO: read the PMW3901 planar speed here.
    // Suggested unit: mm/s.
    // Suggested sign:
    //   positive pitch_speed_mmps -> body-forward direction
    //   positive roll_speed_mmps  -> body-right direction
    // Example:
    // *pitch_speed_mmps = pmw3901_read_pitch_speed_mmps();
    // *roll_speed_mmps = pmw3901_read_roll_speed_mmps();

    return false;
}

void balance_init(void)
{
    filter_lp1_init(&balance_controller.pitch_gyro_lpf, 0.1f);
    filter_lp1_init(&balance_controller.roll_gyro_lpf, 0.9f);
    filter_lp1_init(&balance_controller.pitch_gyro_d_err_lpf, 0.1f);
    filter_lp1_init(&balance_controller.roll_gyro_d_err_lpf, 0.1f);
    filter_lp1_init(&balance_controller.pitch_angle_d_lpf, 0.1f);
    filter_lp1_init(&balance_controller.roll_angle_d_lpf, 0.1f);
    filter_lp1_init(&balance_controller.pitch_speed_lpf, 0.2f);
    filter_lp1_init(&balance_controller.roll_speed_lpf, 0.2f);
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
    balance_controller.planar_speed_valid = 0U;

    balance_controller.pitch_gyro_lpf.last_out = 0.0f;
    balance_controller.roll_gyro_lpf.last_out = 0.0f;
    balance_controller.pitch_gyro_d_err_lpf.last_out = 0.0f;
    balance_controller.roll_gyro_d_err_lpf.last_out = 0.0f;
    balance_controller.pitch_angle_d_lpf.last_out = 0.0f;
    balance_controller.roll_angle_d_lpf.last_out = 0.0f;
    balance_controller.pitch_speed_lpf.last_out = 0.0f;
    balance_controller.roll_speed_lpf.last_out = 0.0f;
}

void balance_control_loop(void)
{
    static uint16 tick_pitch_gyro = 0;
    static uint16 tick_roll_gyro = 0;
    static uint16 tick_pitch_angle = 0;
    static uint16 tick_roll_angle = 0;
    static uint16 tick_pitch_speed = 0;
    static uint16 tick_roll_speed = 0;
    attitude_sample_t sample;
    float measured_pitch_speed = 0.0f;
    float measured_roll_speed = 0.0f;

    if (!attitude_get_sample(&sample))
    {
        return;
    }

    if (balance_read_planar_speed(&measured_pitch_speed, &measured_roll_speed))
    {
        balance_controller.actual_pitch_speed =
            filter_lp1_calc(&balance_controller.pitch_speed_lpf, measured_pitch_speed);
        balance_controller.actual_roll_speed =
            filter_lp1_calc(&balance_controller.roll_speed_lpf, measured_roll_speed);
        balance_controller.planar_speed_valid = 1U;
    }
    else
    {
        balance_controller.planar_speed_valid = 0U;
    }

    if (++tick_pitch_speed >= balance_controller.pitch_speed_controller.param.period
        || balance_controller.pitch_speed_controller.param.period == 0)
    {
        tick_pitch_speed = 0;

        if (balance_controller.planar_speed_valid)
        {
            float err_pitch_speed;

            err_pitch_speed = balance_controller.target_pitch_speed
                            - balance_controller.actual_pitch_speed;

            if (fabsf(err_pitch_speed) < BALANCE_PITCH_SPEED_DEADZONE_MMPS)
            {
                err_pitch_speed = 0.0f;
            }

            balance_controller.err_pitch_speed = err_pitch_speed;
            balance_controller.output_pitch_speed_angle =
                pid_calculate(&balance_controller.pitch_speed_controller, err_pitch_speed, 0.0f);
            balance_update_integrate_flag(&balance_controller.pitch_speed_controller);
        }
        else
        {
            pid_reset(&balance_controller.pitch_speed_controller);
            balance_controller.actual_pitch_speed = 0.0f;
            balance_controller.err_pitch_speed = 0.0f;
            balance_controller.output_pitch_speed_angle = 0.0f;
            balance_controller.pitch_speed_lpf.last_out = 0.0f;
        }
    }

    if (++tick_roll_speed >= balance_controller.roll_speed_controller.param.period
        || balance_controller.roll_speed_controller.param.period == 0)
    {
        tick_roll_speed = 0;

        if (balance_controller.planar_speed_valid)
        {
            float err_roll_speed;

            err_roll_speed = balance_controller.target_roll_speed
                           - balance_controller.actual_roll_speed;

            if (fabsf(err_roll_speed) < BALANCE_ROLL_SPEED_DEADZONE_MMPS)
            {
                err_roll_speed = 0.0f;
            }

            balance_controller.err_roll_speed = err_roll_speed;
            balance_controller.output_roll_speed_angle =
                pid_calculate(&balance_controller.roll_speed_controller, err_roll_speed, 0.0f);
            balance_update_integrate_flag(&balance_controller.roll_speed_controller);
        }
        else
        {
            pid_reset(&balance_controller.roll_speed_controller);
            balance_controller.actual_roll_speed = 0.0f;
            balance_controller.err_roll_speed = 0.0f;
            balance_controller.output_roll_speed_angle = 0.0f;
            balance_controller.roll_speed_lpf.last_out = 0.0f;
        }
    }

    if (++tick_pitch_angle >= balance_controller.pitch_angle_controller.param.period
        || balance_controller.pitch_angle_controller.param.period == 0)
    {
        float effective_target_pitch_angle;
        float err_angle;
        float raw_gyro;
        float d_err_angle;

        tick_pitch_angle = 0;
        balance_controller.actual_pitch_angle = sample.angle.pitch;
        effective_target_pitch_angle = balance_controller.target_pitch_angle
                                     + balance_controller.output_pitch_speed_angle;
        err_angle = effective_target_pitch_angle - balance_controller.actual_pitch_angle;

        raw_gyro = sample.imu_data.gyro_y;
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

        tick_pitch_gyro = 0;

        raw_gyro = sample.imu_data.gyro_y;
        balance_controller.actual_pitch_gyro =
            filter_lp1_calc(&balance_controller.pitch_gyro_lpf, raw_gyro);

        err_gyro = balance_controller.target_pitch_gyro - balance_controller.actual_pitch_gyro;
        raw_d_err = err_gyro - balance_controller.pitch_gyro_controller.last_error;
        d_err_gyro = filter_lp1_calc(&balance_controller.pitch_gyro_d_err_lpf, raw_d_err);

        balance_controller.output_pitch_gyro =
            pid_calculate(&balance_controller.pitch_gyro_controller, err_gyro, d_err_gyro);
        balance_update_integrate_flag(&balance_controller.pitch_gyro_controller);
    }

    if (++tick_roll_angle >= balance_controller.roll_angle_controller.param.period
        || balance_controller.roll_angle_controller.param.period == 0)
    {
        float effective_target_roll_angle;
        float err_angle;
        float raw_gyro;
        float d_err_angle;

        tick_roll_angle = 0;

        balance_controller.actual_roll_angle = sample.angle.roll;
        effective_target_roll_angle = balance_controller.target_roll_angle
                                    + balance_controller.output_roll_speed_angle;
        err_angle = effective_target_roll_angle - balance_controller.actual_roll_angle;

        raw_gyro = sample.imu_data.gyro_x;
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

        tick_roll_gyro = 0;

        raw_gyro = sample.imu_data.gyro_x;
        balance_controller.actual_roll_gyro =
            filter_lp1_calc(&balance_controller.roll_gyro_lpf, raw_gyro);

        err_gyro = balance_controller.target_roll_gyro - balance_controller.actual_roll_gyro;
        raw_d_err = err_gyro - balance_controller.roll_gyro_controller.last_error;
        d_err_gyro = filter_lp1_calc(&balance_controller.roll_gyro_d_err_lpf, raw_d_err);

        balance_controller.output_roll_gyro =
            pid_calculate(&balance_controller.roll_gyro_controller, err_gyro, d_err_gyro);
        balance_update_integrate_flag(&balance_controller.roll_gyro_controller);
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

uint8 balance_get_planar_speed_valid(void)
{
    return balance_controller.planar_speed_valid;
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
