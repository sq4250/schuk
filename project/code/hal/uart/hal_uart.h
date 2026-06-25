#pragma once

#include "zf_common_typedef.h"
#include "zf_driver_uart.h"

#define HAL_UART_INDEX      UART_1
#define HAL_UART_BAUDRATE   115200
#define HAL_UART_TX         UART1_TX_P04_1
#define HAL_UART_RX         UART1_RX_P04_0

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*hal_uart_rx_cb_t)(uint8 byte);

void    hal_uart_init(void);
void    hal_uart_add_rx_callback(hal_uart_rx_cb_t cb);
void    hal_uart_callback(void);
void    hal_uart_write(const uint8 *data, uint16 len);

#ifdef __cplusplus
}
#endif
