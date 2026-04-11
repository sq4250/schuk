#include "height.h"
#include "device_manager.h"
#include "tfmini.h"
#include "algo/zvel_esti/zvel_esti.h"
#include "attitude.h"
#include "phys_const.h"
#include "utils.h"
#include <math.h>

static volatile height_controller_t height_controller;
static device_handle_t *tfmini_dev = NULL;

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

    if ((tfmini_dev != NULL) && (tfmini_dev->device != NULL) && (tfmini_dev->type == DEVICE_TFMINI))
    {
        tfmini_obj_t *sensor = (tfmini_obj_t *)tfmini_dev->device;

        *distance_mm = (float)tfmini_read(tfmini_dev, NULL);
        *sensor_valid = (sensor->status == TFMINI_STATUS_VALID) ? 1U : 0U;
        return true;
    }

    *sensor_valid = 0U;
    return false;
}

void height_init(void)
{
    tfmini_dev = device_get(DEVICE_TFMINI);

    filter_lp1_init(&height_controller.velocity_lpf, 0.5f);
    filter_lp1_init(&height_controller.velocity_d_lpf, 0.1f);
    filter_lp1_init(&height_controller.height_lpf, 0.1f);
    filter_lp1_init(&height_controller.height_d_lpf, 0.2f);
    filter_bw2_init(&height_controller.height_d_bw2, 100.0f, 5.0f);
    filter_bw2_init(&height_controller.velocity_bw2, 200.0f, 10.0f);
    filter_bw2_init(&height_controller.velocity_d_bw2, 200.0f, 30.0f);
    filter_bw2_init(&height_controller.height_bw2, 100.0f, 50.0f);
    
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

    height_controller.velocity_lpf.last_out = 0.0f;
    height_controller.velocity_d_lpf.last_out = 0.0f;
    height_controller.height_lpf.last_out = 0.0f;
    height_controller.height_d_lpf.last_out = 0.0f;
    height_controller.sensor_valid = 0U;
}

static void height_control_height() {
    float measured_height = 0.0f;
    uint8 sensor_valid = 0U;

    // 读取高度传感器
    if (!height_read_measurement(&measured_height, &sensor_valid) || !sensor_valid) { // 传感器数据无效
        height_controller.target_velocity = 0.0f;
        return;
    } else if(measured_height >= HEIGHT_LIMIT_MM) { // 高度超限
        height_controller.target_velocity = 0.0f;
        return;
    }

    // TODO: 这里需要添加跳跃突变的处理逻辑
    // height_controller.actual_height = filter_lp1_calc(&height_controller.height_lpf, measured_height);
    height_controller.actual_height = filter_bw2_calc(&height_controller.height_bw2, measured_height);
    float err = height_controller.target_height - height_controller.actual_height;
    // d_err_height = filter_lp1_calc(&height_controller.height_d_lpf, -zvel_esti_read());
    float d_err = filter_bw2_calc(&height_controller.height_d_bw2, -zvel_esti_read());

    height_controller.target_velocity = pid_calculate(&height_controller.height_controller, err, d_err);

    // printf("%f,%f\n", height_controller.actual_height, height_controller.target_height);
    pid_anti_windup(&height_controller.height_controller);
}

static void height_control_velocity() {
    float measured_acceleration = 0.0f;
    float d_err;
    // 读取垂直加速度
    if (height_read_vertical_acceleration(&measured_acceleration))
    {
        // d_err = filter_lp1_calc(&height_controller.velocity_d_lpf, measured_acceleration);
        d_err = filter_bw2_calc(&height_controller.velocity_d_bw2, measured_acceleration);
    }
    else
    {
        d_err = 0.0f;
    }
    // height_controller.actual_velocity = filter_lp1_calc(&height_controller.velocity_lpf, zvel_esti_read());
    height_controller.actual_velocity = filter_bw2_calc(&height_controller.velocity_bw2, zvel_esti_read());
    // height_controller.actual_velocity = zvel_esti_read();

    float err = height_controller.target_velocity - height_controller.actual_velocity;
    height_controller.output_throttle = pid_calculate(&height_controller.velocity_controller, err, -d_err);

    // printf("%.1f, %.1f\n", height_controller.actual_velocity, height_controller.output_throttle);

    pid_anti_windup(&height_controller.velocity_controller);
}

void height_control_loop(void)
{
    static uint16 tick_height = 0;
    static uint16 tick_velocity = 0;

    if (!tfmini_dev)
    {
        return;
    }

    // 高度环
    if (++tick_height >= height_controller.height_controller.param.period
        || height_controller.height_controller.param.period == 0)
    {
        tick_height = 0;
        height_control_height();
    }

    // 速度环
    if (++tick_velocity >= height_controller.velocity_controller.param.period
        || height_controller.velocity_controller.param.period == 0)
    {
        tick_velocity = 0;
        height_control_velocity();
    }
}

float height_get_throttle_output(void)
{
    return height_controller.output_throttle;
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
