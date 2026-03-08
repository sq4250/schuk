#ifndef _DEVICE_WIRELESS_UART_H_
#define _DEVICE_WIRELESS_UART_H_

#include "zf_common_typedef.h"
#include "data_link.h"
#include "zf_common_fifo.h"
#include "zf_driver_uart.h"
#include "zf_driver_gpio.h"
#include "zf_device_type.h"

#define WIRELESS_UART_BUFFER_SIZE       (64)
#define WIRELESS_UART_TIMEOUT_COUNT     (500)

typedef struct {
    uart_index_enum  uart_index;
    uint32           baud_rate;
    uart_tx_pin_enum tx_pin;
    uart_rx_pin_enum rx_pin;
    gpio_pin_enum    rts_pin;
} wireless_uart_config_t;

typedef struct {
    uart_index_enum  uart_index;
    uint32           baud_rate;
    uart_tx_pin_enum tx_pin;
    uart_rx_pin_enum rx_pin;
    gpio_pin_enum    rts_pin;
    fifo_struct      fifo;
    uint8            buffer[WIRELESS_UART_BUFFER_SIZE];
    uint8            temp_data;
} wireless_uart_ctx_t;

#ifdef __cplusplus
extern "C"
{
#endif

    const data_link_ops_t *wireless_uart_get_ops(void);

#ifdef __cplusplus
}
#endif

#endif // _DEVICE_WIRELESS_UART_H_
