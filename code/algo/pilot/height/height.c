#include "height.h"
#include "imu.h"
#include "attitude.h"
#include "device_manager.h"
#include "vl53l0x.h"
#include "debug_log.h"
#include <stdio.h>
#include <math.h>

static volatile height_controller_t height_controller;
static device_handle_t *vl53l0x_dev = NULL;

static float lerp(float a, float b, float t)
{
    return a + (b - a) * t;
}

static void height_interpolate_pid_params(float current_height, pid_param_t *out_param)
{
    uint8 i;

    for (i = 0; i < HEIGHT_PID_SEGMENTS - 1; i++)
    {
        float h1 = height_controller.pid_segments[i].height;
        float h2 = height_controller.pid_segments[i + 1].height;

        if (current_height >= h1 && current_height <= h2)
        {
            float ratio;
            const pid_param_t *p1;
            const pid_param_t *p2;

            height_controller.active_segment_index = i;

            if (h2 <= h1)
            {
                *out_param = height_controller.pid_segments[i].pid_param;
                return;
            }

            ratio = (current_height - h1) / (h2 - h1);
            p1 = &height_controller.pid_segments[i].pid_param;
            p2 = &height_controller.pid_segments[i + 1].pid_param;

            out_param->kp = lerp(p1->kp, p2->kp, ratio);
            out_param->ki = lerp(p1->ki, p2->ki, ratio);
            out_param->kd = lerp(p1->kd, p2->kd, ratio);
            out_param->output_max = lerp(p1->output_max, p2->output_max, ratio);
            out_param->integrate_max = lerp(p1->integrate_max, p2->integrate_max, ratio);

            out_param->period = p1->period;
            out_param->loop_enabled = p1->loop_enabled;
            out_param->polarity = p1->polarity;
            out_param->integrate_flag = p1->integrate_flag;
            out_param->output_limit_flag = p1->output_limit_flag;
            out_param->integrate_limit_flag = p1->integrate_limit_flag;
            out_param->integrate_separation_flag = p1->integrate_separation_flag;
            out_param->integrate_separation_err = p1->integrate_separation_err;
            out_param->err_limit_flag = p1->err_limit_flag;
            out_param->err_max = p1->err_max;
            return;
        }
    }

    if (current_height < height_controller.pid_segments[0].height)
    {
        height_controller.active_segment_index = 0U;
        *out_param = height_controller.pid_segments[0].pid_param;
    }
    else
    {
        height_controller.active_segment_index = (HEIGHT_PID_SEGMENTS > 1U) ? (HEIGHT_PID_SEGMENTS - 2U) : 0U;
        *out_param = height_controller.pid_segments[HEIGHT_PID_SEGMENTS - 1].pid_param;
    }
}

void height_init(void)
{
    vl53l0x_dev = device_get(DEVICE_VL53L0X);

    filter_lp1_init(&height_controller.height_lpf, 0.1f);
    filter_lp1_init(&height_controller.height_d_lpf, 0.1f);

    height_controller.last_height = 0.0f;
    height_controller.active_segment_index = 0U;
    height_controller.sensor_valid = 0U;

    height_controller.pid_segments[0].height = 0.0f;
    height_controller.pid_segments[1].height = 150.0f;
    height_controller.pid_segments[2].height = 400.0f;
}

void height_reset(void)
{
    pid_reset(&height_controller.height_controller);

    height_controller.actual_height = 0.0f;
    height_controller.output_throttle = 0.0f;
    height_controller.err_height = 0.0f;
    height_controller.height_lpf.last_out = 0.0f;
    height_controller.height_d_lpf.last_out = 0.0f;
    height_controller.last_height = 0.0f;
    height_controller.active_segment_index = 0U;
    height_controller.sensor_valid = 0U;
}

void height_control_loop(void)
{
    static uint16 tick_height = 0;

    if (!vl53l0x_dev)
    {
        return;
    }

    if (++tick_height >= height_controller.height_controller.param.period
        || height_controller.height_controller.param.period == 0)
    {
        pid_param_t interpolated_param;
        float err_height;
        float d_height;
        float d_err_height;
        vl53l0x_obj_t *vl53l0x;

        tick_height = 0;
        vl53l0x = (vl53l0x_obj_t *)vl53l0x_dev->device;

        if (vl53l0x)
        {
            uint16 distance_mm = 0U;
            uint8 range_status = 0xFFU;

            if (vl53l0x_read(vl53l0x, &distance_mm, &range_status))
            {
                height_controller.sensor_valid = (range_status == VL53L0X_STATUS_VALID) ? 1U : 0U;
                if (height_controller.sensor_valid)
                {
                    float raw_height = (float)distance_mm;
                    height_controller.actual_height = filter_lp1_calc(&height_controller.height_lpf, raw_height);
                }
            }
            else
            {
                height_controller.sensor_valid = 0U;
            }
        }

        height_interpolate_pid_params(height_controller.actual_height, &interpolated_param);
        height_controller.height_controller.param = interpolated_param;

        err_height = height_controller.target_height - height_controller.actual_height;
        if (fabsf(err_height) < HEIGHT_DEADZONE)
        {
            err_height = 0.0f;
        }

        height_controller.err_height = err_height;

        d_height = height_controller.last_height - height_controller.actual_height;
        d_err_height = filter_lp1_calc(&height_controller.height_d_lpf, d_height);
        height_controller.last_height = height_controller.actual_height;

        height_controller.output_throttle = pid_calculate(&height_controller.height_controller, err_height, d_err_height);

        if (height_controller.height_controller.param.output_limit_flag)
        {
            float output_abs = fabsf(height_controller.height_controller.output);
            float limit = height_controller.height_controller.param.output_max;
            height_controller.height_controller.param.integrate_flag = (output_abs < limit * 0.99f) ? 1U : 0U;
        }
    }
}

float height_get_throttle_output(void)
{
    return height_controller.output_throttle;
}

float height_get_err_height(void)
{
    return height_controller.err_height;
}

float height_get_actual_height(void)
{
    return height_controller.actual_height;
}

uint8 height_get_active_segment_index(void)
{
    return height_controller.active_segment_index;
}

uint8 height_get_sensor_valid(void)
{
    return height_controller.sensor_valid;
}

void height_set_target(float target_height)
{
    height_controller.target_height = target_height;
}

float height_get_target(void)
{
    return height_controller.target_height;
}

void height_set_height_pid(const pid_param_t *param)
{
    if (param == NULL)
    {
        return;
    }

    height_controller.height_controller.param = *param;
}

void height_set_pid_segment(uint8 segment_index, float height, const pid_param_t *param)
{
    if (segment_index >= HEIGHT_PID_SEGMENTS || param == NULL)
    {
        return;
    }

    height_controller.pid_segments[segment_index].height = height;
    height_controller.pid_segments[segment_index].pid_param = *param;
}

const height_pid_segment_t *height_get_pid_segment(uint8 segment_index)
{
    if (segment_index >= HEIGHT_PID_SEGMENTS)
    {
        return NULL;
    }

    return &height_controller.pid_segments[segment_index];
}

volatile pid_param_t *height_get_height_pid(void)
{
    return &height_controller.height_controller.param;
}
