#pragma once
#include "zf_common_typedef.h"
#include "zf_driver_uart.h"

#define UART_CH_GCS   0
#define UART_CH_CAR   1
#define UART_CH_IMGA  2
#define UART_CH_IMGB  3

typedef void (*uart_cb_t)(uint8 byte);

void uart_init_ch(uint8 ch, uart_index_enum idx, uint32 baud,
                  uart_tx_pin_enum tx, uart_rx_pin_enum rx);
void uart_ch_bind(uint8 ch, uart_index_enum idx);  /* 仅绑定通道映射 (跨核 TX 用) */
void uart_cb_add(uint8 ch, uart_cb_t cb);
void uart_isr(uint8 ch);
void uart_write(uint8 ch, const uint8 *data, uint16 len);
