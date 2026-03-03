#include "app_rte_bridge.h"
#include "rte.h"
#include "balance.h"
#include "turn.h"

// 将应用层（RTE 参数等）的桥接更新独立出来
// 请在主程序 main 函数的 while(1) 大循环中调用此函数
void app_rte_bridge_task(void) {
    rte_pid_tune_t pid;
    
    // 1. 处理期望的速度/转向下发
    // (由于 rte_chassis_target_t 已被移除，暂不支持目标下发)
    
    // 2. 处理在线修改 PID 参数
    if (rte_read_pid_tune(&pid)) {
        // 判断需要修改哪一个控制器的 PID
        switch (pid.id) {
            case PID_ID_PITCH_ANGLE:
                balance_set_pitch_angle_pid(pid.p, pid.i, pid.d);
                break;
            case PID_ID_PITCH_GYRO:
                balance_set_pitch_gyro_pid(pid.p, pid.i, pid.d);
                break;
            case PID_ID_ROLL_ANGLE:
                balance_set_roll_angle_pid(pid.p, pid.i, pid.d);
                break;
            case PID_ID_ROLL_GYRO:
                balance_set_roll_gyro_pid(pid.p, pid.i, pid.d);
                break;
            case PID_ID_TURN_ANGLE:
                turn_set_angle_pid(pid.p, pid.i, pid.d);
                break;
            case PID_ID_TURN_GYRO:
                turn_set_gyro_pid(pid.p, pid.i, pid.d);
                break;
            default:
                break;
        }
    }
    
    // 3. 处理系统层命令信号
    rte_sys_cmd_t cmd;
    if (rte_read_sys_cmd(&cmd)) {
        // 例如：处理电机失能/使能
        // 如果 cmd.motor_enabled 为 0，可能去关掉 PWM 输出等
    }
}
