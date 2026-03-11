#include "balance.h"
#include "imu.h"
#include "attitude.h"
#include "device_manager.h"
#include "debug_log.h"
#include <stdio.h>

static volatile balance_controller_t balance_controller;
static device_handle_t *imu_dev = NULL;

void balance_init(void) {
    // 预留的初始化函数
    imu_dev = device_get(DEVICE_IMU);
}

void balance_reset(void) {
    pid_reset(&balance_controller.pitch_angle_controller);
    pid_reset(&balance_controller.pitch_gyro_controller);
    pid_reset(&balance_controller.roll_angle_controller);
    pid_reset(&balance_controller.roll_gyro_controller);

    balance_controller.target_pitch_gyro = 0.0f;
    balance_controller.target_roll_gyro = 0.0f;
    balance_controller.target_pitch_angle = 0.0f;
    balance_controller.target_roll_angle = 0.0f;

    balance_controller.actual_pitch_gyro = 0.0f;
    balance_controller.actual_roll_gyro = 0.0f;
    balance_controller.actual_pitch_angle = 0.0f;
    balance_controller.actual_roll_angle = 0.0f;

    balance_controller.output_pitch_gyro = 0.0f;
    balance_controller.output_roll_gyro = 0.0f;
}

void balance_control_loop(void) {
    // 1 ms中断运行
    static uint16 tick_pitch_gyro = 0;
    static uint16 tick_roll_gyro = 0;
    static uint16 tick_pitch_angle = 0;
    static uint16 tick_roll_angle = 0;
    
    if (!imu_dev) return; // 安全防护
    
    // pitch 角度环
    if (++tick_pitch_angle >= balance_controller.pitch_angle_controller.param.period
        || balance_controller.pitch_angle_controller.param.period == 0) {
        // 周期为 0 时当成 1ms 处理
        tick_pitch_angle = 0;

        balance_controller.actual_pitch_angle = attitude_get_pitch();
        float err_angle = balance_controller.target_pitch_angle - balance_controller.actual_pitch_angle;
        float d_err_angle = err_angle - balance_controller.pitch_angle_controller.last_error;

        balance_controller.target_pitch_gyro = pid_calculate(&balance_controller.pitch_angle_controller, err_angle, d_err_angle);
    }
    
    // pitch 角速度环
    if (++tick_pitch_gyro >= balance_controller.pitch_gyro_controller.param.period
        || balance_controller.pitch_gyro_controller.param.period == 0) {
        // 周期为 0 时当成 1ms 处理
        tick_pitch_gyro = 0;

        balance_controller.actual_pitch_gyro = attitude_get_imu_data().gyro_y;
        float err_gyro = balance_controller.target_pitch_gyro - balance_controller.actual_pitch_gyro;
        float d_err_gyro = err_gyro - balance_controller.pitch_gyro_controller.last_error;

        balance_controller.output_pitch_gyro = pid_calculate(&balance_controller.pitch_gyro_controller, err_gyro, d_err_gyro);
    } 

    // roll 角度环
    if (++tick_roll_angle >= balance_controller.roll_angle_controller.param.period
        || balance_controller.roll_angle_controller.param.period == 0) {
        // 周期为 0 时当成 1ms 处理
        tick_roll_angle = 0;

        balance_controller.actual_roll_angle = attitude_get_roll();
        float err_angle = balance_controller.target_roll_angle - balance_controller.actual_roll_angle;
        float d_err_angle = err_angle - balance_controller.roll_angle_controller.last_error;

        balance_controller.target_roll_gyro = pid_calculate(&balance_controller.roll_angle_controller, err_angle, d_err_angle);
    }

    // roll 角速度环
    if (++tick_roll_gyro >= balance_controller.roll_gyro_controller.param.period
        || balance_controller.roll_gyro_controller.param.period == 0) {
        // 周期为 0 时当成 1ms 处理
        tick_roll_gyro = 0;

        balance_controller.actual_roll_gyro = attitude_get_imu_data().gyro_x;
        float err_gyro = balance_controller.target_roll_gyro - balance_controller.actual_roll_gyro;
        float d_err_gyro = err_gyro - balance_controller.roll_gyro_controller.last_error;

        balance_controller.output_roll_gyro = pid_calculate(&balance_controller.roll_gyro_controller, err_gyro, d_err_gyro);
        // printf("%.3f\n", balance_controller.roll_gyro_controller.param.kp);
    }
}

float balance_get_pitch_output(void) {
    return balance_controller.output_pitch_gyro;
}

float balance_get_roll_output(void) {
    return balance_controller.output_roll_gyro;
}

// ---------------- 调参与控制接口实现 ----------------

void balance_set_target(float target_pitch, float target_roll) {
    balance_controller.target_pitch_angle = target_pitch;
    balance_controller.target_roll_angle = target_roll;
}

void balance_set_pitch_angle_pid(const pid_param_t *param) {
    if (param == NULL) return;
    balance_controller.pitch_angle_controller.param = *param;
}

void balance_set_pitch_gyro_pid(const pid_param_t *param) {
    if (param == NULL) return;
    balance_controller.pitch_gyro_controller.param = *param;
}

void balance_set_roll_angle_pid(const pid_param_t *param) {
    if (param == NULL) return;
    balance_controller.roll_angle_controller.param = *param;
}

void balance_set_roll_gyro_pid(const pid_param_t *param) {
    if (param == NULL) return;
    balance_controller.roll_gyro_controller.param = *param;
}

volatile pid_param_t * balance_get_pitch_angle_pid(void) {
    return &balance_controller.pitch_angle_controller.param;
}

volatile pid_param_t * balance_get_pitch_gyro_pid(void) {
    return &balance_controller.pitch_gyro_controller.param;
}

volatile pid_param_t * balance_get_roll_angle_pid(void) {
    return &balance_controller.roll_angle_controller.param;
}

volatile pid_param_t * balance_get_roll_gyro_pid(void) {
    return &balance_controller.roll_gyro_controller.param;
}
