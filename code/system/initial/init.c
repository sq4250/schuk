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
#include "zf_common_debug.h"
#include "zf_common_headfile.h"
#include "zf_driver_uart.h"

device_manager_t manager;
static receiver_t s_debug_receiver;

void system_init(void)
{
    device_handle_t *debug_dev = NULL;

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
    uart_link_config_t dbg_cfg = {
        .uart_index = UART_0,
        .baud_rate = 115200,
        .tx_pin = UART0_TX_P00_1,
        .rx_pin = UART0_RX_P00_0,
    };

    // 1) 先初始化并绑定调试串口，确保后续外设初始化日志可见
    manager.debug_uart = data_link_init(uart_link_get_ops(), &dbg_cfg);
    printf_redirect_bind(&manager.debug_uart);
    debug_info_init();

    // 2) 再初始化其他设备
    // manager.motor_rb =
    //     motor_init(MOTOR_TYPE_PWM_ONLY, TCPWM_CH03_P02_4, NC, 50, 500, 800, 0);

    // manager.motor_lb =
    //     motor_init(MOTOR_TYPE_PWM_ONLY, TCPWM_CH12_P01_0, NC, 50, 500, 800, 0);

    // manager.motor_rf =
    //     motor_init(MOTOR_TYPE_PWM_ONLY, TCPWM_CH11_P01_1, NC, 50, 500, 800, 0);

    // manager.motor_lf =
    //     motor_init(MOTOR_TYPE_PWM_ONLY, TCPWM_CH13_P00_3, NC, 50, 500, 800, 0);

    // manager.imu = imu_init(imu660ra_get_ops(), SPI_2,
    //                        SPI2_CLK_P15_2, SPI2_MOSI_P15_1, SPI2_MISO_P15_0,
    //                        P15_3);
    // manager.comm = data_link_init(wifi_spi_get_ops(), &comm_cfg);

    // 3) 最后统一注册进设备管理器
    device_init(&manager);

    debug_dev = device_get(DEVICE_DEBUG_UART);
    receiver_manager_clear();

    if ((NULL != debug_dev) && (NULL != debug_dev->device) && ((data_link_t *)debug_dev->device)->ops)
    {
        receiver_init(&s_debug_receiver, (data_link_t *)debug_dev->device);
        receiver_manager_register(&s_debug_receiver);
    }
}

void system_background_task(void)
{
    receiver_service_all();
    dispatcher_poll_rte();
}
