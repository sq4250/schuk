#include "balance.h"
#include "imu.h"
#include "attitude.h"
#include "device_manager.h"
#include "debug_log.h"
#include <stdio.h>
#include <math.h>

static volatile balance_controller_t balance_controller;
static device_handle_t *imu_dev = NULL;

void balance_init(void) {
    // 预留的初始化函数
    imu_dev = device_get(DEVICE_IMU);

    // 初始化滤波器
    filter_lp1_init(&balance_controller.pitch_gyro_lpf, 0.1f);
    filter_lp1_init(&balance_controller.roll_gyro_lpf, 0.9f);
    filter_lp1_init(&balance_controller.pitch_gyro_d_err_lpf, 0.1f);
    filter_lp1_init(&balance_controller.roll_gyro_d_err_lpf, 0.1f);
    filter_lp1_init(&balance_controller.pitch_angle_d_lpf, 0.1f);
    filter_lp1_init(&balance_controller.roll_angle_d_lpf, 0.1f);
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

    // 重置滤波器
    balance_controller.pitch_gyro_lpf.last_out = 0.0f;
    balance_controller.roll_gyro_lpf.last_out = 0.0f;
    balance_controller.pitch_gyro_d_err_lpf.last_out = 0.0f;
    balance_controller.roll_gyro_d_err_lpf.last_out = 0.0f;
    balance_controller.pitch_angle_d_lpf.last_out = 0.0f;
    balance_controller.roll_angle_d_lpf.last_out = 0.0f;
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

        // 使用滤波后的真实角速度作为微分项
        float raw_gyro = attitude_get_imu_data().gyro_y;
        float d_err_angle = filter_lp1_calc(&balance_controller.pitch_angle_d_lpf, raw_gyro);

        balance_controller.target_pitch_gyro = pid_calculate(&balance_controller.pitch_angle_controller, err_angle, d_err_angle);
    }

    // pitch 角速度环
    if (++tick_pitch_gyro >= balance_controller.pitch_gyro_controller.param.period
        || balance_controller.pitch_gyro_controller.param.period == 0) {
        // 周期为 0 时当成 1ms 处理
        tick_pitch_gyro = 0;

        // 角速度滤波
        float raw_gyro = attitude_get_imu_data().gyro_y;
        balance_controller.actual_pitch_gyro = filter_lp1_calc(&balance_controller.pitch_gyro_lpf, raw_gyro);

        float err_gyro = balance_controller.target_pitch_gyro - balance_controller.actual_pitch_gyro;
        float raw_d_err = err_gyro - balance_controller.pitch_gyro_controller.last_error;

        // 微分项滤波
        float d_err_gyro = filter_lp1_calc(&balance_controller.pitch_gyro_d_err_lpf, raw_d_err);

        balance_controller.output_pitch_gyro = pid_calculate(&balance_controller.pitch_gyro_controller, err_gyro, d_err_gyro);

        // 抗积分饱和：检查输出是否达到限幅
        if (balance_controller.pitch_gyro_controller.param.output_limit_flag) {
            float output_abs = fabsf(balance_controller.pitch_gyro_controller.output);
            float limit = balance_controller.pitch_gyro_controller.param.output_max;
            balance_controller.pitch_gyro_controller.param.integrate_flag = (output_abs < limit * 0.99f) ? 1U : 0U;
        }
    } 

    // roll 角度环
    if (++tick_roll_angle >= balance_controller.roll_angle_controller.param.period
        || balance_controller.roll_angle_controller.param.period == 0) {
        // 周期为 0 时当成 1ms 处理
        tick_roll_angle = 0;

        balance_controller.actual_roll_angle = attitude_get_roll();
        float err_angle = balance_controller.target_roll_angle - balance_controller.actual_roll_angle;

        // 使用滤波后的真实角速度作为微分项
        float raw_gyro = attitude_get_imu_data().gyro_x;
        float d_err_angle = filter_lp1_calc(&balance_controller.roll_angle_d_lpf, raw_gyro);

        balance_controller.target_roll_gyro = pid_calculate(&balance_controller.roll_angle_controller, err_angle, d_err_angle);
    }

    // roll 角速度环
    if (++tick_roll_gyro >= balance_controller.roll_gyro_controller.param.period
        || balance_controller.roll_gyro_controller.param.period == 0) {
        // 周期为 0 时当成 1ms 处理
        tick_roll_gyro = 0;

        // 角速度滤波
        float raw_gyro = attitude_get_imu_data().gyro_x;
        balance_controller.actual_roll_gyro = filter_lp1_calc(&balance_controller.roll_gyro_lpf, raw_gyro);

        float err_gyro = balance_controller.target_roll_gyro - balance_controller.actual_roll_gyro;
        float raw_d_err = err_gyro - balance_controller.roll_gyro_controller.last_error;

        // 微分项滤波
        float d_err_gyro = filter_lp1_calc(&balance_controller.roll_gyro_d_err_lpf, raw_d_err);

        balance_controller.output_roll_gyro = pid_calculate(&balance_controller.roll_gyro_controller, err_gyro, d_err_gyro);

        // 抗积分饱和：检查输出是否达到限幅
        if (balance_controller.roll_gyro_controller.param.output_limit_flag) {
            float output_abs = fabsf(balance_controller.roll_gyro_controller.output);
            float limit = balance_controller.roll_gyro_controller.param.output_max;
            balance_controller.roll_gyro_controller.param.integrate_flag = (output_abs < limit * 0.99f) ? 1U : 0U;
        }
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
