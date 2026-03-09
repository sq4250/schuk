#include "state.h"
#include "zf_driver_pit.h"
#include "attitude.h"
#include "utils.h"
#include <math.h>
#include "init.h"
#include "motor.h"

static uint8 system_running_flag = 1; // 系统运行状态标志 1: 运行中 0: 停止

void state_check()
{
    // // 系统状态检测
    // if (fabsf(attitude_get_pitch()) > 70.0f || fabsf(attitude_get_roll()) > 70.0f)
    // {
    //     system_running_flag = 0; // 系统异常 停止运行
    //     pit_disable(CCU60_CH0);  // 失能控制中断

    //     // 停止所有电机
    //     motor_set_duty(&lf, 0);
    //     motor_set_duty(&lb, 0);
    //     motor_set_duty(&rf, 0);
    //     motor_set_duty(&rb, 0);
    // }
}

uint8 state_get_flag()
{
    return system_running_flag;
}

void state_set_flag(uint8 flag)
{
    system_running_flag = (flag != 0) ? 1 : 0;
}
