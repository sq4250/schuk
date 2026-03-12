#include "turn.h"
#include "attitude.h"
#include "imu.h"
#include "device_manager.h"
#include <math.h>

static turn_controller_t turn_controller;
static device_handle_t *imu_dev = NULL;

void turn_init(void) {
    // 预留的初始化函数
    imu_dev = device_get(DEVICE_IMU);

    // 初始化滤波器
    filter_lp1_init(&turn_controller.turn_gyro_lpf, 0.3f);
    filter_lp1_init(&turn_controller.turn_gyro_d_err_lpf, 0.2f);
    filter_lp1_init(&turn_controller.turn_angle_d_lpf, 0.3f);
}

void turn_reset(void) {
    pid_reset(&turn_controller.turn_angle_controller);
    pid_reset(&turn_controller.turn_gyro_controller);

    turn_controller.target_angle = 0.0f;
    turn_controller.target_gyro = 0.0f;
    turn_controller.actual_angle = 0.0f;
    turn_controller.actual_gyro = 0.0f;
    turn_controller.output_gyro = 0.0f;

    // 重置滤波器
    turn_controller.turn_gyro_lpf.last_out = 0.0f;
    turn_controller.turn_gyro_d_err_lpf.last_out = 0.0f;
    turn_controller.turn_angle_d_lpf.last_out = 0.0f;
}

void turn_control_loop(void) {
    // 1 ms中断运行
    static uint16 tick_angle = 0;
    static uint16 tick_gyro = 0;

    if (!imu_dev) return;

    if (++tick_angle >= turn_controller.turn_angle_controller.param.period
        || turn_controller.turn_angle_controller.param.period == 0) {
        tick_angle = 0;

        turn_controller.actual_angle = attitude_get_yaw();
        float err_angle = turn_controller.target_angle - turn_controller.actual_angle;

        // 使用滤波后的真实角速度作为微分项
        float raw_gyro = attitude_get_imu_data().gyro_z;
        float d_err_angle = filter_lp1_calc(&turn_controller.turn_angle_d_lpf, raw_gyro);

        turn_controller.target_gyro = pid_calculate(&turn_controller.turn_angle_controller, err_angle, d_err_angle);
    }

    if (++tick_gyro >= turn_controller.turn_gyro_controller.param.period
        || turn_controller.turn_gyro_controller.param.period == 0) {
        tick_gyro = 0;

        // 角速度滤波
        float raw_gyro = attitude_get_imu_data().gyro_z;
        turn_controller.actual_gyro = filter_lp1_calc(&turn_controller.turn_gyro_lpf, raw_gyro);

        float err_gyro = turn_controller.target_gyro - turn_controller.actual_gyro;
        float raw_d_err = err_gyro - turn_controller.turn_gyro_controller.last_error;

        // 微分项滤波
        float d_err_gyro = filter_lp1_calc(&turn_controller.turn_gyro_d_err_lpf, raw_d_err);

        turn_controller.output_gyro = pid_calculate(&turn_controller.turn_gyro_controller, err_gyro, d_err_gyro);

        // 抗积分饱和：检查输出是否达到限幅
        if (turn_controller.turn_gyro_controller.param.output_limit_flag) {
            float output_abs = fabsf(turn_controller.turn_gyro_controller.output);
            float limit = turn_controller.turn_gyro_controller.param.output_max;
            turn_controller.turn_gyro_controller.param.integrate_flag = (output_abs < limit * 0.99f) ? 1U : 0U;
        }
    }
}

float turn_get_output(void) {
    return turn_controller.output_gyro;
}

// ---------------- 调参与控制接口实现 ----------------

void turn_set_target(float target_angle, float target_gyro) {
    turn_controller.target_angle = target_angle;
    turn_controller.target_gyro = target_gyro;
}

void turn_set_angle_pid(const pid_param_t *param) {
    if (param == NULL) return;
    turn_controller.turn_angle_controller.param = *param;
}

void turn_set_gyro_pid(const pid_param_t *param) {
    if (param == NULL) return;
    turn_controller.turn_gyro_controller.param = *param;
}

pid_param_t * turn_get_angle_pid(void) {
    return &turn_controller.turn_angle_controller.param;
}

pid_param_t * turn_get_gyro_pid(void) {
    return &turn_controller.turn_gyro_controller.param;
}
