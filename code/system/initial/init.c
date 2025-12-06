#include "init.h"
#include "zf_driver_pit.h"
#include "test.h"
#include "imu.h"
#include "attitude.h"
#include "basic_control.h"
#include "receiver.h"
#include "zf_driver_pit.h"

stp23l_obj_t stp23l;
motor_obj_t pf, rb, rf, pb;

static void pid_update_callback(vuint8 pid_index, const float *params)
{
    basic_control_update_pid_params(pid_index, params);
}

void system_init(void)
{
    // stp23l = stp23l_init(UART_2, UART2_RX_P10_0, UART2_TX_P10_1, 230400);

    wireless_uart_init();
    receiver_init(pid_update_callback);

    // imu_init(IMU_DEVICE_963RA);
    // attitude_init(ATTITUDE_EKF);

    // // motor 初始化（频率待定）
    // pf = motor_init(ATOM0_CH4_P22_3, 50, 500, 800);
    // rb = motor_init(ATOM0_CH1_P22_0, 50, 500, 800);
    // rf = motor_init(ATOM0_CH0_P22_1, 50, 500, 800);
    // pb = motor_init(ATOM0_CH3_P22_2, 50, 500, 800);

    // system_delay_ms(5000); // 等待电调初始化完成

    // test_system();

    // basic_control_init();
    // pit_ms_init(CCU60_CH0, 5); // 控制中断 1ms
    // pit_ms_init(CCU60_CH1, 1); // 姿态解算中断 1ms
}