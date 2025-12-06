#include "basic_control.h"
#include "balance.h"
#include "turn.h"
#include "height.h"
#include "init.h"

// PID参数配置
// - 0-p, 1-i, 2-d, 3-p2, 4-dt, 5-run_flag,
// 6- err_limit_flag, 7 - err_max, 8 - integrate_limit_flag,
// 9- integrate_max, 10 - integrate_separation_flag, 11 -integrate_separation_err,
// 12 - control_output_limit_flag, 13 - control_output_max, 14 - polarity

float params[7][15] = {
    {80.0, 600.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 1.0, 100.0, 0.0, 0.0, 1.0, 200.0, 1.0}, // pitch 角速度环
    {0.05, 0.0, 0.0, 0.0, 5.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 30.0, -1.0},     // pitch 角度环
    {80.0, 600.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 1.0, 100.0, 0.0, 0.0, 1.0, 200.0, 1.0}, // roll 角速度环
    {0.05, 0.0, 0.0, 0.0, 5.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 30.0, -1.0},     // roll 角度环
    {10.0, 0.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 100.0, -1.0},    // turn 角速度环
    {0.0, 0.0, 0.0, 0.0, 5.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 100.0, 1.0},      // turn 角度环
    {0.0, 0.0, 0.0, 0.0, 5.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 9999.0, 1.0}      // height 高度环
};

void basic_control_init()
{
    balance_control_pitch_angle_vel_init(params[0]);
    balance_control_pitch_angle_init(params[1]);
    balance_control_roll_angle_vel_init(params[2]);
    balance_control_roll_angle_init(params[3]);
    turn_control_angle_vel_init(params[4]);
    turn_control_angle_init(params[5]);
    height_control_init(params[6]);
}

void basic_control_callback()
{
    // float pitch_diff = balance_control_pitch();
    // float roll_diff = balance_control_roll();

    float pitch_diff = 0.0f;
    float roll_diff = 0.0f;

    float turn_diff = turn_control();
    // float base_duty = height_control();
    float base_duty = 600.0f;

    float pf_duty = base_duty + pitch_diff + turn_diff;
    float pb_duty = base_duty - pitch_diff + turn_diff;

    float rf_duty = base_duty + roll_diff - turn_diff;
    float rb_duty = base_duty - roll_diff - turn_diff;

    motor_set_pwm(&pf, (vint32)(pf_duty));
    motor_set_pwm(&pb, (vint32)(pb_duty));
    // printf("pf: %.2f pb: %.2f diff: %.2f\r\n", pf_duty, pb_duty, pitch_diff);
    motor_set_pwm(&rf, (vint32)(rf_duty));
    motor_set_pwm(&rb, (vint32)(rb_duty));
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     更新PID参数
// 参数说明     pid_index       PID控制器索引 (0-6)
// 参数说明     new_params      PID参数数组指针 (15个float参数)
// 返回参数     void
// 使用示例     basic_control_update_pid_params(0, new_params);
// 备注信息     0-pitch角速度环, 1-pitch角度环, 2-roll角速度环, 3-roll角度环,
//              4-turn角速度环, 5-turn角度环, 6-height高度环
//-------------------------------------------------------------------------------------------------------------------
void basic_control_update_pid_params(uint8 pid_index, const float *new_params)
{
    if(pid_index >= 7 || new_params == NULL)
    {
        return;
    }
    
    // 更新参数数组
    for(uint8 i = 0; i < 15; i++)
    {
        params[pid_index][i] = new_params[i];
    }
    
    // 重新初始化对应的PID控制器
    switch(pid_index)
    {
        case 0:
            balance_control_pitch_angle_vel_init(params[0]);
            break;
        case 1:
            balance_control_pitch_angle_init(params[1]);
            break;
        case 2:
            balance_control_roll_angle_vel_init(params[2]);
            break;
        case 3:
            balance_control_roll_angle_init(params[3]);
            break;
        case 4:
            turn_control_angle_vel_init(params[4]);
            break;
        case 5:
            turn_control_angle_init(params[5]);
            break;
        case 6:
            height_control_init(params[6]);
            break;
        default:
            break;
    }
}