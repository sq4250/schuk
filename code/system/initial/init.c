#include "init.h"
#include "zf_driver_pit.h"
#include "test.h"
#include "imu.h"
#include "attitude.h"
#include "basic_control.h"
#include "receiver.h"
#include "zf_driver_pit.h"

stp23l_obj_t stp23l;
motor_obj_t lf, lb, rf, rb;
beep_obj_t beep;

static void pid_update_callback(vuint8 pid_index, const float *params)
{
    basic_control_update_pid_params(pid_index, params);
}

void system_init(void)
{
    // stp23l = stp23l_init(UART_2, UART2_RX_P10_0, UART2_TX_P10_1, 230400);

    // wireless_uart_init();
    // receiver_init(pid_update_callback);
    // printf("system init complete!\n");
    beep = beep_init(P32_4);
    imu_init(IMU_DEVICE_ICM42688);
    attitude_init(ATTITUDE_EKF);

    // beep_keep(&beep, 1000);

    // // // motor 初始化（频率待定）
    lf = motor_init(ATOM0_CH4_P02_4, 50, 500, 800);
    lb = motor_init(ATOM0_CH5_P02_5, 50, 500, 800);
    rf = motor_init(ATOM0_CH6_P02_6, 50, 500, 800);
    rb = motor_init(ATOM0_CH7_P02_7, 50, 500, 800);

    system_delay_ms(1000); // 等待电调初始化完成

    // beep_keep(&beep, 1000);

    basic_control_init();

    system_delay_ms(2000); // 等待电调初始化完成
    beep_keep(&beep, 1000);

    pit_ms_init(CCU60_CH0, 5); // 控制中断 1ms
    pit_ms_init(CCU60_CH1, 1); // 姿态解算中断 1ms
    pit_ms_init(CCU61_CH0, 100);
    // test_system();
}