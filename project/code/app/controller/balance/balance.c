#include "balance.h"
#include "hal/imu/hal_imu.h"
#include "core/attitude/attitude.h"
#include "core/world_estimator/world_estimator.h"
#include "config.h"
#include <math.h>
#include <string.h>

typedef struct {
    pid_t pitch_gyro_controller, pitch_angle_controller;
    pid_t roll_gyro_controller, roll_angle_controller;
    pid_t pitch_speed_controller, roll_speed_controller;
    pid_t pitch_position_controller, roll_position_controller;
    
    float target_pitch_gyro, target_roll_gyro;
    float target_pitch_angle, target_roll_angle;
    float target_pitch_speed, target_roll_speed;
    float target_pitch_position, target_roll_position;
    float actual_pitch_gyro, actual_roll_gyro;
    float actual_pitch_angle, actual_roll_angle;
    float actual_pitch_speed, actual_roll_speed;
    float actual_pitch_position, actual_roll_position;
    float output_pitch_gyro, output_roll_gyro;

    filter_bw2_t pitch_gyro_lpf, roll_gyro_lpf;
    filter_bw2_t pitch_gyro_d_err_bw2, roll_gyro_d_err_bw2;
    filter_bw2_t pitch_angle_d_bw2, roll_angle_d_bw2;
    filter_bw2_t pitch_speed_bw2, roll_speed_bw2;
    filter_bw2_t pitch_speed_d_err_bw2, roll_speed_d_err_bw2;
    filter_bw2_t pitch_position_d_bw2, roll_position_d_bw2;
} balance_controller_t;

static balance_controller_t balance_controller;

void balance_init(void)
{
    static const pid_param_t gyro_pid  = {BAL_GYRO_PID_KP,  BAL_GYRO_PID_KI,  BAL_GYRO_PID_KD,  BAL_GYRO_PERIOD};
    static const pid_param_t angle_pid = {BAL_ANGLE_PID_KP, BAL_ANGLE_PID_KI, BAL_ANGLE_PID_KD, BAL_ANGLE_PERIOD};
    static const pid_param_t speed_pid = {BAL_SPEED_PID_KP, BAL_SPEED_PID_KI, BAL_SPEED_PID_KD, BAL_SPEED_PERIOD};
    static const pid_param_t pos_pid   = {BAL_POS_PID_KP,   BAL_POS_PID_KI,   BAL_POS_PID_KD,   BAL_POS_PERIOD};

    pid_init(&balance_controller.pitch_gyro_controller,  &gyro_pid);
    pid_init(&balance_controller.roll_gyro_controller,   &gyro_pid);
    pid_init(&balance_controller.pitch_angle_controller, &angle_pid);
    pid_init(&balance_controller.roll_angle_controller,  &angle_pid);
    pid_init(&balance_controller.pitch_speed_controller, &speed_pid);
    pid_init(&balance_controller.roll_speed_controller,  &speed_pid);
    pid_init(&balance_controller.pitch_position_controller, &pos_pid);
    pid_init(&balance_controller.roll_position_controller,  &pos_pid);

    float fs_gyro = 1000.0f / BAL_GYRO_PERIOD;
    float fs_spd  = 1000.0f / BAL_SPEED_PERIOD;
    float fs_pos  = 1000.0f / BAL_POS_PERIOD;

    filter_bw2_init(&balance_controller.pitch_gyro_lpf,         fs_gyro, BAL_GYRO_BW2_FC);
    filter_bw2_init(&balance_controller.roll_gyro_lpf,          fs_gyro, BAL_GYRO_BW2_FC);
    filter_bw2_init(&balance_controller.pitch_gyro_d_err_bw2,   fs_gyro, BAL_GYRO_D_ERR_BW2_FC);
    filter_bw2_init(&balance_controller.roll_gyro_d_err_bw2,    fs_gyro, BAL_GYRO_D_ERR_BW2_FC);
    filter_bw2_init(&balance_controller.pitch_angle_d_bw2,      fs_gyro, BAL_ANGLE_D_BW2_FC);
    filter_bw2_init(&balance_controller.roll_angle_d_bw2,       fs_gyro, BAL_ANGLE_D_BW2_FC);
    filter_bw2_init(&balance_controller.pitch_speed_bw2,        fs_spd,  BAL_SPEED_BW2_FC);
    filter_bw2_init(&balance_controller.roll_speed_bw2,         fs_spd,  BAL_SPEED_BW2_FC);
    filter_bw2_init(&balance_controller.pitch_speed_d_err_bw2,  fs_spd,  BAL_SPEED_D_ERR_BW2_FC);
    filter_bw2_init(&balance_controller.roll_speed_d_err_bw2,   fs_spd,  BAL_SPEED_D_ERR_BW2_FC);
    filter_bw2_init(&balance_controller.pitch_position_d_bw2,   fs_pos,  BAL_POS_D_BW2_FC);
    filter_bw2_init(&balance_controller.roll_position_d_bw2,    fs_pos,  BAL_POS_D_BW2_FC);
}

void balance_reset(void)
{
    pid_reset(&balance_controller.pitch_angle_controller);
    pid_reset(&balance_controller.pitch_gyro_controller);
    pid_reset(&balance_controller.roll_angle_controller);
    pid_reset(&balance_controller.roll_gyro_controller);
    pid_reset(&balance_controller.pitch_speed_controller);
    pid_reset(&balance_controller.roll_speed_controller);
    pid_reset(&balance_controller.pitch_position_controller);
    pid_reset(&balance_controller.roll_position_controller);

    balance_controller.target_pitch_gyro     = 0.0f;
    balance_controller.target_roll_gyro      = 0.0f;
    balance_controller.target_pitch_angle    = 0.0f;
    balance_controller.target_roll_angle     = 0.0f;
    balance_controller.target_pitch_speed    = 0.0f;
    balance_controller.target_roll_speed     = 0.0f;
    balance_controller.target_pitch_position = 0.0f;
    balance_controller.target_roll_position  = 0.0f;

    balance_controller.actual_pitch_gyro     = 0.0f;
    balance_controller.actual_roll_gyro      = 0.0f;
    balance_controller.actual_pitch_angle    = 0.0f;
    balance_controller.actual_roll_angle     = 0.0f;
    balance_controller.actual_pitch_speed    = 0.0f;
    balance_controller.actual_roll_speed     = 0.0f;
    balance_controller.actual_pitch_position = 0.0f;
    balance_controller.actual_roll_position  = 0.0f;

    balance_controller.output_pitch_gyro = 0.0f;
    balance_controller.output_roll_gyro  = 0.0f;

    memset(&balance_controller.pitch_gyro_lpf,        0, sizeof(filter_bw2_t));
    memset(&balance_controller.roll_gyro_lpf,         0, sizeof(filter_bw2_t));
    memset(&balance_controller.pitch_gyro_d_err_bw2,  0, sizeof(filter_bw2_t));
    memset(&balance_controller.roll_gyro_d_err_bw2,   0, sizeof(filter_bw2_t));
    memset(&balance_controller.pitch_angle_d_bw2,     0, sizeof(filter_bw2_t));
    memset(&balance_controller.roll_angle_d_bw2,      0, sizeof(filter_bw2_t));
    memset(&balance_controller.pitch_speed_bw2,       0, sizeof(filter_bw2_t));
    memset(&balance_controller.roll_speed_bw2,        0, sizeof(filter_bw2_t));
    memset(&balance_controller.pitch_speed_d_err_bw2, 0, sizeof(filter_bw2_t));
    memset(&balance_controller.roll_speed_d_err_bw2,  0, sizeof(filter_bw2_t));
    memset(&balance_controller.pitch_position_d_bw2,  0, sizeof(filter_bw2_t));
    memset(&balance_controller.roll_position_d_bw2,   0, sizeof(filter_bw2_t));
}

void balance_control_loop(void)
{
    static uint16 tick_pitch_gyro     = 0;
    static uint16 tick_roll_gyro      = 0;
    static uint16 tick_pitch_angle    = 0;
    static uint16 tick_roll_angle     = 0;
    static uint16 tick_pitch_speed    = 0;
    static uint16 tick_roll_speed     = 0;
    static uint16 tick_pitch_position = 0;
    static uint16 tick_roll_position  = 0;

    /* ── pitch 位置环 ── */
    if (++tick_pitch_position >= balance_controller.pitch_position_controller.param.period
        || balance_controller.pitch_position_controller.param.period == 0)
    {
        tick_pitch_position = 0;

        const drone_world_state_t *dw = world_est_get();
        balance_controller.actual_pitch_position = dw->north;

        float err   = balance_controller.target_pitch_position
                    - balance_controller.actual_pitch_position;
        float d_err = filter_bw2_calc(&balance_controller.pitch_position_d_bw2,
                                      -dw->vn);

        balance_controller.target_pitch_speed = pid_calculate(
            &balance_controller.pitch_position_controller, err, d_err);
    }

    /* ── pitch 速度环 ── */
    if (++tick_pitch_speed >= balance_controller.pitch_speed_controller.param.period
        || balance_controller.pitch_speed_controller.param.period == 0)
    {
        tick_pitch_speed = 0;

        const drone_world_state_t *dw = world_est_get();
        balance_controller.actual_pitch_speed =
            filter_bw2_calc(&balance_controller.pitch_speed_bw2, dw->vn);

        float err   = balance_controller.target_pitch_speed
                    - balance_controller.actual_pitch_speed;
        float raw_d = err - balance_controller.pitch_speed_controller.last_error;
        float d_err = filter_bw2_calc(&balance_controller.pitch_speed_d_err_bw2, raw_d);

        balance_controller.target_pitch_angle = pid_calculate(
            &balance_controller.pitch_speed_controller, err, d_err);
    }

    /* ── pitch 角度环 ── */
    if (++tick_pitch_angle >= balance_controller.pitch_angle_controller.param.period
        || balance_controller.pitch_angle_controller.param.period == 0)
    {
        tick_pitch_angle = 0;

        imu_data_t  imu = hal_imu_read();
        attitude_t *att = attitude_get();

        balance_controller.actual_pitch_angle = att->pitch;
        float err_angle = balance_controller.target_pitch_angle
                        - balance_controller.actual_pitch_angle;
        float d_err_angle = filter_bw2_calc(&balance_controller.pitch_angle_d_bw2, imu.gyro_y);

        balance_controller.target_pitch_gyro = pid_calculate(
            &balance_controller.pitch_angle_controller, err_angle, d_err_angle);
    }

    /* ── pitch 角速度环 ── */
    if (++tick_pitch_gyro >= balance_controller.pitch_gyro_controller.param.period
        || balance_controller.pitch_gyro_controller.param.period == 0)
    {
        tick_pitch_gyro = 0;

        imu_data_t imu = hal_imu_read();
        balance_controller.actual_pitch_gyro =
            filter_bw2_calc(&balance_controller.pitch_gyro_lpf, imu.gyro_y);

        float err_gyro = balance_controller.target_pitch_gyro
                       - balance_controller.actual_pitch_gyro;
        float raw_d_err = err_gyro - balance_controller.pitch_gyro_controller.last_error;
        float d_err_gyro = filter_bw2_calc(&balance_controller.pitch_gyro_d_err_bw2,
                                           raw_d_err);

        balance_controller.output_pitch_gyro = pid_calculate(
            &balance_controller.pitch_gyro_controller, err_gyro, d_err_gyro);
    }

    /* ── roll 位置环 ── */
    if (++tick_roll_position >= balance_controller.roll_position_controller.param.period
        || balance_controller.roll_position_controller.param.period == 0)
    {
        tick_roll_position = 0;

        const drone_world_state_t *dw = world_est_get();
        balance_controller.target_roll_position  = 0.0f;
        balance_controller.actual_roll_position  = dw->west;

        float err   = balance_controller.target_roll_position
                    - balance_controller.actual_roll_position;
        float d_err = filter_bw2_calc(&balance_controller.roll_position_d_bw2,
                                      -dw->vw);

        balance_controller.target_roll_speed = pid_calculate(
            &balance_controller.roll_position_controller, err, d_err);
    }

    /* ── roll 速度环 ── */
    if (++tick_roll_speed >= balance_controller.roll_speed_controller.param.period
        || balance_controller.roll_speed_controller.param.period == 0)
    {
        tick_roll_speed = 0;

        const drone_world_state_t *dw = world_est_get();
        balance_controller.actual_roll_speed =
            filter_bw2_calc(&balance_controller.roll_speed_bw2, dw->vw);

        float err   = balance_controller.target_roll_speed
                    - balance_controller.actual_roll_speed;
        float raw_d = err - balance_controller.roll_speed_controller.last_error;
        float d_err = filter_bw2_calc(&balance_controller.roll_speed_d_err_bw2, raw_d);

        balance_controller.target_roll_angle = pid_calculate(
            &balance_controller.roll_speed_controller, err, d_err);
    }

    /* ── roll 角度环 ── */
    if (++tick_roll_angle >= balance_controller.roll_angle_controller.param.period
        || balance_controller.roll_angle_controller.param.period == 0)
    {
        tick_roll_angle = 0;

        imu_data_t  imu = hal_imu_read();
        attitude_t *att = attitude_get();

        balance_controller.actual_roll_angle = att->roll;
        float err_angle = balance_controller.target_roll_angle
                        - balance_controller.actual_roll_angle;
        float d_err_angle = filter_bw2_calc(&balance_controller.roll_angle_d_bw2, imu.gyro_x);

        balance_controller.target_roll_gyro = pid_calculate(
            &balance_controller.roll_angle_controller, err_angle, d_err_angle);
    }

    /* ── roll 角速度环 ── */
    if (++tick_roll_gyro >= balance_controller.roll_gyro_controller.param.period
        || balance_controller.roll_gyro_controller.param.period == 0)
    {
        tick_roll_gyro = 0;

        imu_data_t imu = hal_imu_read();
        balance_controller.actual_roll_gyro =
            filter_bw2_calc(&balance_controller.roll_gyro_lpf, imu.gyro_x);

        float err_gyro = balance_controller.target_roll_gyro
                       - balance_controller.actual_roll_gyro;
        float raw_d_err = err_gyro - balance_controller.roll_gyro_controller.last_error;
        float d_err_gyro = filter_bw2_calc(&balance_controller.roll_gyro_d_err_bw2,
                                           raw_d_err);

        balance_controller.output_roll_gyro = pid_calculate(
            &balance_controller.roll_gyro_controller, err_gyro, d_err_gyro);
    }
}

float balance_get_pitch_output(void) { return balance_controller.output_pitch_gyro; }
float balance_get_roll_output(void)  { return balance_controller.output_roll_gyro; }

void balance_set_target(float pitch_angle, float roll_angle) {
    balance_controller.target_pitch_angle = pitch_angle;
    balance_controller.target_roll_angle  = roll_angle;
}

void balance_freeze(void)
{
    pid_freeze(&balance_controller.pitch_position_controller);
    pid_freeze(&balance_controller.pitch_speed_controller);
    pid_freeze(&balance_controller.pitch_angle_controller);
    pid_freeze(&balance_controller.pitch_gyro_controller);
    pid_freeze(&balance_controller.roll_position_controller);
    pid_freeze(&balance_controller.roll_speed_controller);
    pid_freeze(&balance_controller.roll_angle_controller);
    pid_freeze(&balance_controller.roll_gyro_controller);
}

void balance_thaw(void)
{
    pid_thaw(&balance_controller.pitch_position_controller);
    pid_thaw(&balance_controller.pitch_speed_controller);
    pid_thaw(&balance_controller.pitch_angle_controller);
    pid_thaw(&balance_controller.pitch_gyro_controller);
    pid_thaw(&balance_controller.roll_position_controller);
    pid_thaw(&balance_controller.roll_speed_controller);
    pid_thaw(&balance_controller.roll_angle_controller);
    pid_thaw(&balance_controller.roll_gyro_controller);
}
