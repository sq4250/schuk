#include "init.h"
#include "attitude.h"
#include "device_manager.h"
#include "imu.h"
// #include "icm42688.h"
#include "imu660ra.h"
#include "motor.h"
#include "test.h"
#include "zf_driver_pit.h"

#include "printf_redirect.h"
#include "uart_link.h"
#include "wifi_spi.h"
#include "receiver.h"
#include "dispatcher.h"
#include "vl53l0x.h"
#include "zf_common_debug.h"
#include "zf_common_headfile.h"
#include "zf_driver_uart.h"
#include "pilot.h"
#include "z_velocity_filter.h"

device_manager_t manager;
static receiver_t s_debug_receiver;

uart_link_config_t dbg_cfg = {
    .uart_index = UART_0,
    .baud_rate = 115200,
    .tx_pin = UART0_TX_P00_1,
    .rx_pin = UART0_RX_P00_0,
};

static void system_msg_init(void);
static void system_device_init(void);
static void system_algo_init(void);
static void system_pit_init(void);

void system_init(void)
{
    system_msg_init();
    system_device_init();
    system_algo_init();
    system_pit_init();    
}

static void system_msg_init() {
    receiver_manager_clear();

    // 1) 先初始化并绑定调试串口，确保后续外设初始化日志可见
    manager.debug_uart = data_link_init(uart_link_get_ops(), &dbg_cfg);
    printf_redirect_bind(&manager.debug_uart);
    debug_info_init();

    receiver_init(&s_debug_receiver, &manager.debug_uart);
    receiver_manager_register(&s_debug_receiver);
}

static void system_device_init() {
    manager.motor_rb =
        motor_init(MOTOR_TYPE_PWM_ONLY, TCPWM_CH03_P02_4, NC, 50, 500, 800, 0);

    manager.motor_lb =
        motor_init(MOTOR_TYPE_PWM_ONLY, TCPWM_CH12_P01_0, NC, 50, 500, 800, 0);

    manager.motor_rf =
        motor_init(MOTOR_TYPE_PWM_ONLY, TCPWM_CH11_P01_1, NC, 50, 500, 800, 0);

    manager.motor_lf =
        motor_init(MOTOR_TYPE_PWM_ONLY, TCPWM_CH13_P00_3, NC, 50, 500, 800, 0);

    manager.imu = imu_init(imu660ra_get_ops(), SPI_2,
                           SPI2_CLK_P15_2, SPI2_MOSI_P15_1, SPI2_MISO_P15_0,
                           P15_3);

    manager.imu = imu_init(imu660ra_get_ops(), SPI_1,
                               SPI1_CLK_P12_2, SPI1_MOSI_P12_1, SPI1_MISO_P12_0, P12_3);
    imu_set_orientation(&manager.imu, IMU_AXIS_Y_POS, IMU_AXIS_Z_POS);
    
    manager.vl53l0x = vl53l0x_init(P19_0, P19_1, P19_2);

    device_init(&manager);   
}

static void system_algo_init() {
    attitude_init(ATTITUDE_EKF);
    pilot_init();
    z_velocity_filter_init(
        1.0f,      // process_noise_vel: 速度过程噪声
        0.01f,     // process_noise_bias: 零偏过程噪声（很小）
        2500.0f,   // measure_noise_tof: TOF速度测量噪声 (1.5mm/0.02s)^2
        0.01f,     // accel_dt: 10ms
        0.02f      // tof_dt: 20ms
    );
}

static void system_pit_init() {
    pit_ms_init(PIT_CH0, 1);
    // pit_ms_init(PIT_CH1, 1);
    pit_ms_init(PIT_CH2, 20);
    pit_ms_init(PIT_CH10, 10);
}
