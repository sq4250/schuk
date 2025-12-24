#include "basic_control.h"
#include "balance.h"
#include "turn.h"
#include "height.h"
#include "init.h"
#include "pid.h"

// PID参数配置
// - 0-p, 1-i, 2-d, 3-p2, 4-dt, 5-run_flag,
// 6- err_limit_flag, 7 - err_max, 8 - integrate_limit_flag,
// 9- integrate_max, 10 - integrate_separation_flag, 11 -integrate_separation_err,
// 12 - control_output_limit_flag, 13 - control_output_max, 14 - polarity

// pitch 角速度环
pid_controller_t balance_pitch_angle_vel = {
    .kp = 13.0,
    .ki = 530.0, // 430
    .kd = 0.1,
    .kp2 = 0.0,
    .time_delta = 1,
    .run_flag = 1,
    .err_limit_flag = 0,
    .err_max = 0.0,
    .integrate_limit_flag = 1,
    .integrate_max = 100.0,
    .integrate_separation_flag = 0,
    .integrate_separation_err = 0.0,
    .control_output_limit_flag = 1,
    .control_output_max = 100.0,
    .polarity = -1.0,
};

// pitch 角度环
pid_controller_t balance_pitch_angle = {
    .kp = 0.005,
    .ki = 0.001,
    .kd = 0.001,
    .kp2 = 0.0,
    .time_delta = 5,
    .run_flag = 1,
    .err_limit_flag = 0,
    .err_max = 0.0,
    .integrate_limit_flag = 1,
    .integrate_max = 2.0,
    .integrate_separation_flag = 1,
    .integrate_separation_err = 5.0,
    .control_output_limit_flag = 1,
    .control_output_max = 30.0,
    .polarity = 1.0,
};

// roll 角速度环
pid_controller_t balance_roll_angle_vel = {
    .kp = 14.0,
    .ki = 430.0,
    .kd = 0.2,
    .kp2 = 0.0,
    .time_delta = 1,
    .run_flag = 1,
    .err_limit_flag = 0,
    .err_max = 0.0,
    .integrate_limit_flag = 1,
    .integrate_max = 2.0,
    .integrate_separation_flag = 0,
    .integrate_separation_err = 0.0,
    .control_output_limit_flag = 1,
    .control_output_max = 100.0,
    .polarity = 1.0,
};

// roll 角度环
pid_controller_t balance_roll_angle = {
    .kp = 0.03,
    .ki = 0.00,
    .kd = 0.00,
    .kp2 = 0.0,
    .time_delta = 5,
    .run_flag = 1,
    .err_limit_flag = 0,
    .err_max = 0.0,
    .integrate_limit_flag = 1,
    .integrate_max = 30.0,
    .integrate_separation_flag = 0,
    .integrate_separation_err = 0.0,
    .control_output_limit_flag = 1,
    .control_output_max = 30.0,
    .polarity = 1.0,
};

// 转向角速度环
pid_controller_t turn_angle_vel = {
    .kp = 0.0,
    .ki = 0.0,
    .kd = 0.0,
    .kp2 = 0.0,
    .time_delta = 1,
    .run_flag = 0,
    .err_limit_flag = 0,
    .err_max = 0.0,
    .integrate_limit_flag = 1,
    .integrate_max = 90.0,
    .integrate_separation_flag = 0,
    .integrate_separation_err = 0.0,
    .control_output_limit_flag = 1,
    .control_output_max = 90.0,
    .polarity = 1.0,
};

// 转向角度环
pid_controller_t turn_angle = {
    .kp = 0.0,
    .ki = 0.0,
    .kd = 0.0,
    .kp2 = 0.0,
    .time_delta = 1,
    .run_flag = 0,
    .err_limit_flag = 0,
    .err_max = 0.0,
    .integrate_limit_flag = 1,
    .integrate_max = 90.0,
    .integrate_separation_flag = 0,
    .integrate_separation_err = 0.0,
    .control_output_limit_flag = 1,
    .control_output_max = 90.0,
    .polarity = 1.0,
};

// 高度环
pid_controller_t height = {
    .kp = 0.0,
    .ki = 0.0,
    .kd = 0.0,
    .kp2 = 0.0,
    .time_delta = 1,
    .run_flag = 0,
    .err_limit_flag = 0,
    .err_max = 0.0,
    .integrate_limit_flag = 1,
    .integrate_max = 90.0,
    .integrate_separation_flag = 0,
    .integrate_separation_err = 0.0,
    .control_output_limit_flag = 1,
    .control_output_max = 90.0,
    .polarity = 1.0,
};

void basic_control_init()
{
    balance_control_pitch_angle_vel_init(&balance_pitch_angle_vel);
    balance_control_pitch_angle_init(&balance_pitch_angle);
    balance_control_roll_angle_vel_init(&balance_roll_angle_vel);
    balance_control_roll_angle_init(&balance_roll_angle);
    turn_control_angle_vel_init(&turn_angle_vel);
    turn_control_angle_init(&turn_angle);
    height_control_init(&height);
}

void basic_control_callback()
{
    float pitch_diff = 0.0f;
    // float roll_diff = 0.0f;

    // float pitch_diff = balance_control_pitch();
    float roll_diff = balance_control_roll();

    float turn_diff = turn_control();

    // float base_duty = height_control();
    float base_duty = 600.0f;

    // 四旋翼风扇控制
    // lf lb
    // rf rb
    float lf_duty = base_duty + pitch_diff + roll_diff + turn_diff;
    float lb_duty = base_duty - pitch_diff + roll_diff - turn_diff;

    float rf_duty = base_duty + pitch_diff - roll_diff - turn_diff;
    float rb_duty = base_duty - pitch_diff - roll_diff + turn_diff;

    motor_set_pwm(&lf, (vint32)(lf_duty));
    motor_set_pwm(&lb, (vint32)(lb_duty));
    // printf("pf: %.2f pb: %.2f diff: %.2f\r\n", pf_duty, pb_duty, pitch_diff);
    motor_set_pwm(&rf, (vint32)(rf_duty));
    motor_set_pwm(&rb, (vint32)(rb_duty));

    // printf("%d %d %d %d\r\n", (vint32)(lf_duty), (vint32)(lb_duty), (vint32)(rf_duty), (vint32)(rb_duty));
}