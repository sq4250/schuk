#ifndef _DEVICE_UART_LINK_H_
#define _DEVICE_UART_LINK_H_

#include "zf_common_typedef.h"
#include "data_link.h"
#include "zf_driver_uart.h"

typedef struct {
    uart_index_enum  uart_index;
    uint32           baud_rate;
    uart_tx_pin_enum tx_pin;
    uart_rx_pin_enum rx_pin;
} uart_link_config_t;

#ifdef __cplusplus
extern "C"
{
#endif

    const data_link_ops_t *uart_link_get_ops(void);

#ifdef __cplusplus
}
#endif

#endif // _DEVICE_UART_LINK_H_
