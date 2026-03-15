#include "height.h"
#include "device_manager.h"
#include "vl53l0x.h"
#include "rte.h"
#include <math.h>

static volatile height_controller_t height_controller;
static device_handle_t *vl53l0x_dev = NULL;
static bool height_multicore_mode = false;

static bool height_read_measurement(float *distance_mm, uint8 *sensor_valid)
{
    if ((distance_mm == NULL) || (sensor_valid == NULL))
    {
        return false;
    }

    if (height_multicore_mode)
    {
        rte_tof_t tof;

        if (rte_read_tof(&tof))
        {
            *distance_mm = tof.distance_mm;
            *sensor_valid = (tof.status == VL53L0X_STATUS_VALID) ? 1U : 0U;
            return true;
        }

        *sensor_valid = 0U;
        return false;
    }

    if ((vl53l0x_dev != NULL) && (vl53l0x_dev->device != NULL) && (vl53l0x_dev->type == DEVICE_VL53L0X))
    {
        vl53l0x_obj_t *sensor = (vl53l0x_obj_t *)vl53l0x_dev->device;

        *distance_mm = (float)vl53l0x_read(vl53l0x_dev, NULL);
        *sensor_valid = (sensor->status == VL53L0X_STATUS_VALID) ? 1U : 0U;
        return true;
    }

    *sensor_valid = 0U;
    return false;
}

void height_init(void)
{
    vl53l0x_dev = device_get(DEVICE_VL53L0X);

    filter_lp1_init(&height_controller.height_lpf, 0.1f);
    filter_lp1_init(&height_controller.height_d_lpf, 0.1f);

    height_controller.last_height = 0.0f;
    height_controller.sensor_valid = 0U;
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
    height_controller.sensor_valid = 0U;
}

void height_control_loop(void)
{
    static uint16 tick_height = 0;

    if ((!height_multicore_mode) && (!vl53l0x_dev))
    {
        return;
    }

    if (++tick_height >= height_controller.height_controller.param.period
        || height_controller.height_controller.param.period == 0)
    {
        float err_height;
        float d_height;
        float d_err_height;
        float measured_height = 0.0f;
        uint8 sensor_valid = 0U;

        tick_height = 0;
        if (height_read_measurement(&measured_height, &sensor_valid))
        {
            height_controller.sensor_valid = sensor_valid;
            if (height_controller.sensor_valid)
            {
                height_controller.actual_height = filter_lp1_calc(&height_controller.height_lpf, measured_height);
            }
        }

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

void height_set_multicore_mode(bool enable)
{
    height_multicore_mode = enable;
}

volatile pid_param_t *height_get_height_pid(void)
{
    return &height_controller.height_controller.param;
}
