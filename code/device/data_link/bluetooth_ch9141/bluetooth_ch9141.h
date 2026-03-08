#ifndef _DEVICE_BLUETOOTH_CH9141_H_
#define _DEVICE_BLUETOOTH_CH9141_H_

#include "zf_common_typedef.h"
#include "data_link.h"
#include "zf_common_fifo.h"
#include "zf_driver_uart.h"
#include "zf_driver_gpio.h"
#include "zf_device_type.h"

#define BLUETOOTH_CH9141_BUFFER_SIZE   (64)
#define BLUETOOTH_CH9141_TIMEOUT_COUNT (500)

typedef struct {
    uart_index_enum  uart_index;
    uint32           baud_rate;
    uart_tx_pin_enum tx_pin;
    uart_rx_pin_enum rx_pin;
    gpio_pin_enum    rts_pin;
} ch9141_config_t;

typedef struct {
    uart_index_enum  uart_index;
    uint32           baud_rate;
    uart_tx_pin_enum tx_pin;
    uart_rx_pin_enum rx_pin;
    gpio_pin_enum    rts_pin;
    fifo_struct      fifo;
    uint8            buffer[BLUETOOTH_CH9141_BUFFER_SIZE];
    uint8            temp_data;
} ch9141_ctx_t;

#ifdef __cplusplus
extern "C"
{
#endif

    const data_link_ops_t *bluetooth_ch9141_get_ops(void);

#ifdef __cplusplus
}
#endif

#endif // _DEVICE_BLUETOOTH_CH9141_H_
