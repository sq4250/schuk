#ifndef _DEVICE_WIFI_UART_H_
#define _DEVICE_WIFI_UART_H_

#include "data_link.h"
#include "zf_driver_uart.h"
#include "zf_driver_gpio.h"

#ifdef __cplusplus
extern "C"
{
#endif

    // 初始化 WiFi UART 设备，返回 data_link_t 对象（与 imu_init / motor_init 一致）
    // WiFi 透传模块通过 UART 接口与 MCU 通信，带 RTS 流控引脚
    data_link_t wifi_uart_init(
        uart_index_enum  uart_index,
        uint32           baud_rate,
        uart_tx_pin_enum tx_pin,
        uart_rx_pin_enum rx_pin,
        gpio_pin_enum    rts_pin     // RTS 流控引脚
    );

#ifdef __cplusplus
}
#endif

#endif // _DEVICE_WIFI_UART_H_
