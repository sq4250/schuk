#include "height.h"
#include "device_manager.h"
#include "vl53l0x.h"
#include "z_velocity_filter.h"
#include "attitude.h"
#include "rte.h"
#include <math.h>

#define HEIGHT_GRAVITY_MSS          (9.7936f)
#define HEIGHT_ACCEL_SCALE_MMSS     (1000.0f)
#define HEIGHT_ACCEL_NORM_MIN_MSS   (1.0f)
#define DEG_TO_RAD_F                (0.01745329252f)
#define HEIGHT_TOF_MAX_RANGE_MM     (1200.0f)
#define HEIGHT_TARGET_LIMIT_MM      (800.0f)
#define HEIGHT_ASCEND_BLOCK_MM      (820.0f)
#define HEIGHT_SENSOR_LOST_GUARD_MM (700.0f)

static volatile height_controller_t height_controller;
static device_handle_t *vl53l0x_dev = NULL;
static bool height_multicore_mode = false;

static float height_clamp_target(float target_height)
{
    if (target_height < 0.0f)
    {
        return 0.0f;
    }

    if (target_height > HEIGHT_TARGET_LIMIT_MM)
    {
        return HEIGHT_TARGET_LIMIT_MM;
    }

    return target_height;
}

static bool height_should_block_ascending(void)
{
    if (height_controller.sensor_valid)
    {
        return (height_controller.actual_height >= HEIGHT_ASCEND_BLOCK_MM);
    }

    return (height_controller.actual_height >= HEIGHT_SENSOR_LOST_GUARD_MM);
}

static bool height_read_vertical_acceleration(float *acceleration_mmss)
{
    imu_data_t imu_data;
    float accel_norm_sq;
    float roll_rad;
    float pitch_rad;
    float cos_roll;
    float sin_roll;
    float cos_pitch;
    float sin_pitch;
    float accel_z_world;

    if (acceleration_mmss == NULL)
    {
        return false;
    }

    imu_data = attitude_get_imu_data();
    accel_norm_sq = imu_data.accel_x * imu_data.accel_x
                  + imu_data.accel_y * imu_data.accel_y
                  + imu_data.accel_z * imu_data.accel_z;

    if (accel_norm_sq < (HEIGHT_ACCEL_NORM_MIN_MSS * HEIGHT_ACCEL_NORM_MIN_MSS))
    {
        return false;
    }

    roll_rad = attitude_get_roll() * DEG_TO_RAD_F;
    pitch_rad = attitude_get_pitch() * DEG_TO_RAD_F;
    cos_roll = cosf(roll_rad);
    sin_roll = sinf(roll_rad);
    cos_pitch = cosf(pitch_rad);
    sin_pitch = sinf(pitch_rad);

    accel_z_world = -sin_pitch * imu_data.accel_x
                  + sin_roll * cos_pitch * imu_data.accel_y
                  + cos_roll * cos_pitch * imu_data.accel_z;

    *acceleration_mmss = (accel_z_world - HEIGHT_GRAVITY_MSS) * HEIGHT_ACCEL_SCALE_MMSS;
    return true;
}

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
    filter_lp1_init(&height_controller.velocity_lpf, 0.2f);
    filter_lp1_init(&height_controller.acceleration_lpf, 0.12f);

    height_controller.sensor_valid = 0U;
}

void height_reset(void)
{
    pid_reset(&height_controller.height_controller);
    pid_reset(&height_controller.velocity_controller);

    height_controller.actual_height = 0.0f;
    height_controller.target_velocity = 0.0f;
    height_controller.actual_velocity = 0.0f;
    height_controller.actual_acceleration = 0.0f;
    height_controller.output_throttle = 0.0f;
    height_controller.err_height = 0.0f;
    height_controller.err_velocity = 0.0f;
    height_controller.height_lpf.last_out = 0.0f;
    height_controller.velocity_lpf.last_out = 0.0f;
    height_controller.acceleration_lpf.last_out = 0.0f;
    height_controller.sensor_valid = 0U;
}

void height_control_loop(void)
{
    static uint16 tick_height = 0;
    static uint16 tick_velocity = 0;
    float measured_acceleration = 0.0f;

    if ((!height_multicore_mode) && (!vl53l0x_dev))
    {
        return;
    }

    height_controller.actual_velocity =
        filter_lp1_calc(&height_controller.velocity_lpf, z_velocity_filter_read());

    if (height_read_vertical_acceleration(&measured_acceleration))
    {
        height_controller.actual_acceleration =
            filter_lp1_calc(&height_controller.acceleration_lpf, measured_acceleration);
    }

    if (++tick_height >= height_controller.height_controller.param.period
        || height_controller.height_controller.param.period == 0)
    {
        float err_height;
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
        height_controller.target_velocity = pid_calculate(&height_controller.height_controller,
                                            err_height,
                                            -height_controller.actual_velocity);

        if ((height_controller.target_velocity > 0.0f) && height_should_block_ascending())
        {
            height_controller.target_velocity = 0.0f;
        }

        if (height_controller.height_controller.param.output_limit_flag)
        {
            float output_abs = fabsf(height_controller.height_controller.output);
            float limit = height_controller.height_controller.param.output_max;
            height_controller.height_controller.param.integrate_flag = (output_abs < limit * 0.99f) ? 1U : 0U;
        }
    }

    if (++tick_velocity >= height_controller.velocity_controller.param.period
        || height_controller.velocity_controller.param.period == 0)
    {
        float err_velocity;
        float d_err_velocity;

        tick_velocity = 0;
        err_velocity = height_controller.target_velocity - height_controller.actual_velocity;
        height_controller.err_velocity = err_velocity;

        d_err_velocity = -height_controller.actual_acceleration;

        height_controller.output_throttle =
            pid_calculate(&height_controller.velocity_controller, err_velocity, d_err_velocity);

        if ((height_controller.output_throttle > 0.0f) && height_should_block_ascending())
        {
            height_controller.output_throttle = 0.0f;
        }

        if (height_controller.velocity_controller.param.output_limit_flag)
        {
            float output_abs = fabsf(height_controller.velocity_controller.output);
            float limit = height_controller.velocity_controller.param.output_max;
            height_controller.velocity_controller.param.integrate_flag = (output_abs < limit * 0.99f) ? 1U : 0U;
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
    height_controller.target_height = height_clamp_target(target_height);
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

void height_set_velocity_pid(const pid_param_t *param)
{
    if (param == NULL)
    {
        return;
    }

    height_controller.velocity_controller.param = *param;
}

void height_set_multicore_mode(bool enable)
{
    height_multicore_mode = enable;
}

volatile pid_param_t *height_get_height_pid(void)
{
    return &height_controller.height_controller.param;
}

volatile pid_param_t *height_get_velocity_pid(void)
{
    return &height_controller.velocity_controller.param;
}
