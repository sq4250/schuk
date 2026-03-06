#ifndef _DEVICE_UART_LINK_H_
#define _DEVICE_UART_LINK_H_

#include "data_link.h"
#include "zf_driver_uart.h"

#ifdef __cplusplus
extern "C"
{
#endif

    // 初始化通用 UART 设备，返回 data_link_t 对象
    data_link_t uart_link_init(
        uart_index_enum  uart_index,
        uint32_t         baud_rate,
        uart_tx_pin_enum tx_pin,
        uart_rx_pin_enum rx_pin
    );

    // 获取操作函数表
    const data_link_ops_t *uart_link_get_ops(void);

#ifdef __cplusplus
}
#endif

#endif // _DEVICE_UART_LINK_H_
