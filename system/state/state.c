#include "state.h"
#include "zf_driver_pit.h"
#include "attitude.h"
#include "utils.h"
#include <math.h>
#include "init.h"
#include "motor.h"

static vuint8 system_running_flag = 1; // 系统运行状态标志 1: 运行中 0: 停止

void state_check()
{
    // // 系统状态检测
    // if (fabsf(attitude_get_pitch()) > 70.0f || fabsf(attitude_get_roll()) > 70.0f)
    // {
    //     system_running_flag = 0; // 系统异常 停止运行
    //     pit_disable(CCU60_CH0);  // 失能控制中断

    //     // 停止所有电机
    //     motor_set_pwm(&lf, 0);
    //     motor_set_pwm(&lb, 0);
    //     motor_set_pwm(&rf, 0);
    //     motor_set_pwm(&rb, 0);
    // }
}

vuint8 state_get_flag()
{
    return system_running_flag;
}