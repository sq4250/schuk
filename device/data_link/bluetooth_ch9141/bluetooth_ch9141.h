#ifndef _DEVICE_BLUETOOTH_CH9141_H_
#define _DEVICE_BLUETOOTH_CH9141_H_

#include "data_link.h"
#include "zf_driver_uart.h"
#include "zf_driver_gpio.h"

#ifdef __cplusplus
extern "C"
{
#endif

    // 初始化 CH9141 蓝牙设备，返回完整的 data_link_t 对象（与 imu_init / motor_init 一致）
    data_link_t bluetooth_ch9141_init(
        uart_index_enum  uart_index,
        uint32           baud_rate,
        uart_tx_pin_enum tx_pin,
        uart_rx_pin_enum rx_pin,
        gpio_pin_enum    rts_pin
    );

#ifdef __cplusplus
}
#endif

#endif // _DEVICE_BLUETOOTH_CH9141_H_
