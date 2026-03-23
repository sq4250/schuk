#include "height.h"
#include "device_manager.h"
#include "vl53l0x.h"
#include "algo/zvel_esti/zvel_esti.h"
#include "attitude.h"
#include "phys_const.h"
#include "utils.h"
#include <math.h>

static volatile height_controller_t height_controller;
static device_handle_t *vl53l0x_dev = NULL;

static bool height_block_up(void)
{
    if (height_controller.sensor_valid)
    {
        return (height_controller.actual_height >= HEIGHT_LIMIT_MM);
    }

    return (height_controller.actual_height >= HEIGHT_LOST_GUARD_MM);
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

    // 加速度模长过小，认为IMU数据异常
    if (accel_norm_sq < 1.0f)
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

    *acceleration_mmss = (accel_z_world - GRAVITY_MSS) * 1000.0f;
    return true;
}

static bool height_read_measurement(float *distance_mm, uint8 *sensor_valid)
{
    if ((distance_mm == NULL) || (sensor_valid == NULL))
    {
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

    filter_lp1_init(&height_controller.velocity_lpf, 0.1f);
    filter_lp1_init(&height_controller.velocity_d_err_lpf, 0.1f);
    filter_lp1_init(&height_controller.height_lpf, 0.1f);
    filter_lp1_init(&height_controller.height_d_lpf, 0.2f);

    height_controller.sensor_valid = 0U;
}

void height_reset(void)
{
    pid_reset(&height_controller.velocity_controller);
    pid_reset(&height_controller.height_controller);

    height_controller.target_velocity = 0.0f;

    height_controller.actual_velocity = 0.0f;
    height_controller.actual_height = 0.0f;

    height_controller.output_throttle = 0.0f;
    height_controller.err_height = 0.0f;
    height_controller.err_velocity = 0.0f;

    height_controller.velocity_lpf.last_out = 0.0f;
    height_controller.velocity_d_err_lpf.last_out = 0.0f;
    height_controller.height_lpf.last_out = 0.0f;
    height_controller.height_d_lpf.last_out = 0.0f;
    height_controller.sensor_valid = 0U;
}

void height_control_loop(void)
{
    static uint16 tick_height = 0;
    static uint16 tick_velocity = 0;

    if (!vl53l0x_dev)
    {
        return;
    }

    // 高度环
    if (++tick_height >= height_controller.height_controller.param.period
        || height_controller.height_controller.param.period == 0)
    {
        float measured_height = 0.0f;
        float d_err_height;
        uint8 sensor_valid = 0U;

        tick_height = 0;

        // 读取速度估计
        height_controller.actual_velocity =
            filter_lp1_calc(&height_controller.velocity_lpf, zvel_esti_read());

        // 读取高度传感器
        if (height_read_measurement(&measured_height, &sensor_valid))
        {
            height_controller.sensor_valid = sensor_valid;
            if (height_controller.sensor_valid)
            {
                height_controller.actual_height = filter_lp1_calc(&height_controller.height_lpf, measured_height);
            }
        }
        height_controller.err_height = height_controller.target_height - height_controller.actual_height;
        // printf("height: target=%.2f mm, actual=%.2f mm, err=%.2f mm\n",
        //        height_controller.target_height,
        //        height_controller.actual_height,
        //        height_controller.err_height);
        d_err_height = filter_lp1_calc(&height_controller.height_d_lpf, -height_controller.actual_velocity);

        height_controller.target_velocity = pid_calculate(&height_controller.height_controller,
                                            height_controller.err_height,
                                            d_err_height);

        if ((height_controller.target_velocity > 0.0f) && height_block_up())
        {
            height_controller.target_velocity = 0.0f;
        }

        pid_anti_windup(&height_controller.height_controller);
    }

    // 速度环
    if (++tick_velocity >= height_controller.velocity_controller.param.period
        || height_controller.velocity_controller.param.period == 0)
    {
        float measured_acceleration = 0.0f;
        float d_err_velocity;

        tick_velocity = 0;

        // 读取垂直加速度
        if (height_read_vertical_acceleration(&measured_acceleration))
        {
            d_err_velocity = filter_lp1_calc(&height_controller.velocity_d_err_lpf, measured_acceleration);
        }
        else
        {
            d_err_velocity = 0.0f;
        }

        height_controller.err_velocity = height_controller.target_velocity - height_controller.actual_velocity;
        height_controller.output_throttle =
            pid_calculate(&height_controller.velocity_controller,
                         height_controller.err_velocity,
                         -d_err_velocity);

        if ((height_controller.output_throttle > 0.0f) && height_block_up())
        {
            height_controller.output_throttle = 0.0f;
        }

        pid_anti_windup(&height_controller.velocity_controller);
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
    CLAMP(target_height, 0.0f, HEIGHT_LIMIT_MM);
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

void height_set_velocity_pid(const pid_param_t *param)
{
    if (param == NULL)
    {
        return;
    }

    height_controller.velocity_controller.param = *param;
}

volatile pid_param_t *height_get_height_pid(void)
{
    return &height_controller.height_controller.param;
}

volatile pid_param_t *height_get_velocity_pid(void)
{
    return &height_controller.velocity_controller.param;
}
