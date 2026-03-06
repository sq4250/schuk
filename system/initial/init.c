#include "init.h"
#include "attitude.h"
#include "device_manager.h"
#include "imu.h"
#include "imu660rc.h"
#include "motor.h"
#include "test.h"
#include "zf_driver_pit.h"

#include "printf_redirect.h"
#include "zf_common_debug.h"
#include "zf_driver_uart.h"
#include "uart_link.h"
#include "zf_common_headfile.h"

stp23l_obj_t stp23l;
motor_obj_t lf, lb, rf, rb;
beep_obj_t beep;

void system_init(void) {
    // data_link 统一初始化示例（ops + config）
    // wifi_spi_config_t comm_cfg = {
    //     .spi_index = SPI_3,
    //     .spi_speed = 30 * 1000 * 1000,
    //     .sck_pin   = SPI3_SCLK_P22_3,
    //     .mosi_pin  = SPI3_MOSI_P22_0,
    //     .miso_pin  = SPI3_MISO_P22_1,
    //     .cs_pin    = P22_2,
    //     .int_pin   = P15_8,
    //     .rst_pin   = P23_1,
    // };
    // uart_link_config_t dbg_cfg = {
    //     .uart_index = UART_0,
    //     .baud_rate  = 115200,
    //     .tx_pin     = UART0_TX_P00_1,
    //     .rx_pin     = UART0_RX_P00_0,
    // };
    // device_manager_t manager = {
    //     // .imu = imu_init(imu660rc_get_ops(), SPI_0,
    //     //                 SPI0_SCLK_P20_11, SPI0_MOSI_P20_14, SPI0_MISO_P20_12, P20_13),
    //     // .comm = data_link_init(wifi_spi_get_ops(), &comm_cfg),
    //     .debug_uart = data_link_init(uart_link_get_ops(), &dbg_cfg),
    // };
    // device_init(&manager);

    // 2) 需要绑定 printf 时，再通过设备管理器取出句柄
    // device_handle_t *debug_handle = device_get(DEVICE_DEBUG_UART);
    // if (debug_handle && debug_handle->device)
    // {
    //     printf_redirect_bind((data_link_t *)debug_handle->device);
    // }

    // // attitude_init(ATTITUDE_EKF);

    // // pit_ms_init(CCU60_CH0, 5); // 控制中断 1ms
    // // pit_ms_init(CCU60_CH1, 1); // 姿态解算中断 1ms
    // // pit_ms_init(CCU61_CH0, 100);
    // // test_system();

    // 初始化调试输出结构，UART 已在 data_link_init(uart_link) 中完成初始化
    // debug_info_init();
}
