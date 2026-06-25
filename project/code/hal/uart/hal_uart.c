#include "hal_uart.h"

#define HAL_UART_MAX_CB  4

static hal_uart_rx_cb_t   s_rx_cb[HAL_UART_MAX_CB];
static uint8              s_rx_cb_cnt;

/* ═══════════════════════════════════════════════════════
 *  公开 API
 * ═══════════════════════════════════════════════════════ */

void hal_uart_init(void)
{
    s_rx_cb_cnt = 0;
    uart_init(HAL_UART_INDEX, HAL_UART_BAUDRATE, HAL_UART_TX, HAL_UART_RX);
    uart_rx_interrupt(HAL_UART_INDEX, 1);
}

void hal_uart_add_rx_callback(hal_uart_rx_cb_t cb)
{
    if (s_rx_cb_cnt < HAL_UART_MAX_CB) {
        s_rx_cb[s_rx_cb_cnt++] = cb;
    }
}

void hal_uart_callback(void)
{
    uint8 byte;
    while (uart_query_byte(HAL_UART_INDEX, &byte)) {
        for (uint8 i = 0; i < s_rx_cb_cnt; i++) {
            s_rx_cb[i](byte);
        }
    }
}

void hal_uart_write(const uint8 *data, uint16 len)
{
    if (!data || !len) return;
    uart_write_buffer(HAL_UART_INDEX, data, len);
}
