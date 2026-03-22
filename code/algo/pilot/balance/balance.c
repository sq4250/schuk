#include "balance.h"
#include "attitude.h"
#include "device_manager.h"
#include "pmw3901.h"
#include "vl53l0x.h"
#include <math.h>
#include <stdio.h>

static volatile balance_controller_t balance_controller;
static device_handle_t *s_pmw3901_dev = NULL;
static device_handle_t *s_vl53l0x_dev = NULL;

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

void balance_init(void)
{
    s_pmw3901_dev = device_get(DEVICE_PMW3901);
    s_vl53l0x_dev = device_get(DEVICE_VL53L0X);

    filter_lp1_init(&balance_controller.pitch_gyro_lpf, 0.9f);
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

    // pitch 速度环
    if (++tick_pitch_speed >= balance_controller.pitch_speed_controller.param.period
        || balance_controller.pitch_speed_controller.param.period == 0)
    {
        tick_pitch_speed = 0;

        // 在速度环内部采集光流数据
        if ((s_pmw3901_dev != NULL) && (s_pmw3901_dev->device != NULL) && (s_pmw3901_dev->type == DEVICE_PMW3901))
        {
            pmw3901_data_t flow_data;
            uint8 flow_updated = 0U;

            flow_data = pmw3901_read(s_pmw3901_dev, &flow_updated);
            if (flow_data.status == 1U)
            {
                float compensated_delta_x, compensated_delta_y;
                imu_data_t imu_data;

                // 获取 IMU 数据用于旋转补偿
                imu_data = attitude_get_imu_data();

                // 旋转补偿：使用陀螺仪数据补偿光流测量值
                compensated_delta_x = (float)flow_data.delta_x;
                compensated_delta_y = (float)flow_data.delta_y;

                // 如果 TOF 传感器可用，应用旋转补偿
                if ((s_vl53l0x_dev != NULL) && (s_vl53l0x_dev->device != NULL) && (s_vl53l0x_dev->type == DEVICE_VL53L0X))
                {
                    vl53l0x_obj_t *tof_sensor = (vl53l0x_obj_t *)s_vl53l0x_dev->device;
                    // 旋转补偿公式：补偿 yaw 和 pitch 轴旋转引起的光流偏移
                    // 假设采样周期约 0.01s，gyro 单位为 °/s，dis 单位为 mm
                    compensated_delta_x += imu_data.gyro_z * 0.01f * tof_sensor->dis / 10.0f;
                    compensated_delta_y -= imu_data.gyro_x * 0.01f * tof_sensor->dis / 10.0f;
                }

                balance_controller.actual_pitch_speed =
                    filter_lp1_calc(&balance_controller.pitch_speed_lpf, -compensated_delta_y);
                balance_controller.planar_speed_valid = 1U;
            }
            else
            {
                balance_controller.planar_speed_valid = 0U;
            }
        }
        else
        {
            balance_controller.planar_speed_valid = 0U;
        }

        if (balance_controller.planar_speed_valid)
        {
            float err_pitch_speed;

            err_pitch_speed = balance_controller.target_pitch_speed
                            - balance_controller.actual_pitch_speed;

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

    // pitch 角度环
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

        // 在角度环内部采集角度和 IMU 数据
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

    // pitch 角速度环
    if (++tick_pitch_gyro >= balance_controller.pitch_gyro_controller.param.period
        || balance_controller.pitch_gyro_controller.param.period == 0)
    {
        float raw_gyro;
        float err_gyro;
        float raw_d_err;
        float d_err_gyro;
        imu_data_t imu_data;

        tick_pitch_gyro = 0;

        // 在角速度环内部采集 IMU 数据
        imu_data = attitude_get_imu_data();

        raw_gyro = imu_data.gyro_y;
        balance_controller.actual_pitch_gyro =
            filter_lp1_calc(&balance_controller.pitch_gyro_lpf, raw_gyro);

        err_gyro = balance_controller.target_pitch_gyro - balance_controller.actual_pitch_gyro;
        raw_d_err = err_gyro - balance_controller.pitch_gyro_controller.last_error;
        d_err_gyro = filter_lp1_calc(&balance_controller.pitch_gyro_d_err_lpf, raw_d_err);

        balance_controller.output_pitch_gyro =
            pid_calculate(&balance_controller.pitch_gyro_controller, err_gyro, d_err_gyro);
        balance_update_integrate_flag(&balance_controller.pitch_gyro_controller);
    }

    // roll 速度环
    if (++tick_roll_speed >= balance_controller.roll_speed_controller.param.period
        || balance_controller.roll_speed_controller.param.period == 0)
    {
        tick_roll_speed = 0;

        // 在速度环内部采集光流数据
        if ((s_pmw3901_dev != NULL) && (s_pmw3901_dev->device != NULL) && (s_pmw3901_dev->type == DEVICE_PMW3901))
        {
            pmw3901_data_t flow_data;
            uint8 flow_updated = 0U;

            flow_data = pmw3901_read(s_pmw3901_dev, &flow_updated);
            if (flow_data.status == 1U)
            {
                float compensated_delta_x, compensated_delta_y;
                imu_data_t imu_data;

                // 获取 IMU 数据用于旋转补偿
                imu_data = attitude_get_imu_data();

                // 旋转补偿：使用陀螺仪数据补偿光流测量值
                compensated_delta_x = (float)flow_data.delta_x;
                compensated_delta_y = (float)flow_data.delta_y;

                // 如果 TOF 传感器可用，应用旋转补偿
                if ((s_vl53l0x_dev != NULL) && (s_vl53l0x_dev->device != NULL) && (s_vl53l0x_dev->type == DEVICE_VL53L0X))
                {
                    vl53l0x_obj_t *tof_sensor = (vl53l0x_obj_t *)s_vl53l0x_dev->device;
                    // 旋转补偿公式：补偿 yaw 和 pitch 轴旋转引起的光流偏移
                    // 假设采样周期约 0.01s，gyro 单位为 °/s，dis 单位为 mm
                    compensated_delta_x += imu_data.gyro_z * 0.01f * tof_sensor->dis / 10.0f;
                    compensated_delta_y -= imu_data.gyro_x * 0.01f * tof_sensor->dis / 10.0f;
                }

                balance_controller.actual_roll_speed =
                    filter_lp1_calc(&balance_controller.roll_speed_lpf, compensated_delta_x);
                balance_controller.planar_speed_valid = 1U;
            }
            else
            {
                balance_controller.planar_speed_valid = 0U;
            }
        }
        else
        {
            balance_controller.planar_speed_valid = 0U;
        }

        if (balance_controller.planar_speed_valid)
        {
            float err_roll_speed;

            err_roll_speed = balance_controller.target_roll_speed
                           - balance_controller.actual_roll_speed;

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

    // roll 角度环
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

        // 在角度环内部采集角度和 IMU 数据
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

    // roll 角速度环
    if (++tick_roll_gyro >= balance_controller.roll_gyro_controller.param.period
        || balance_controller.roll_gyro_controller.param.period == 0)
    {
        float raw_gyro;
        float err_gyro;
        float raw_d_err;
        float d_err_gyro;
        imu_data_t imu_data;

        tick_roll_gyro = 0;

        // 在角速度环内部采集 IMU 数据
        imu_data = attitude_get_imu_data();

        raw_gyro = imu_data.gyro_x;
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
