#include "hal_uart.h"
#include "zf_driver_uart.h"
#include "hal_tick.h"
#include "cmsis_compiler.h"
#include "zf_common_headfile.h"

/* ── 环形缓冲区 ── */
typedef struct {
    uint8  data[BUFFER_SIZE];
    uint16 head;
    uint16 tail;
    uint32 last_rx_ms;
} rx_buf_t;

static volatile rx_buf_t s_rx;

/* ═══════════════════════════════════════════════════════
 *  公开 API
 * ═══════════════════════════════════════════════════════ */

void hal_uart_init(void)
{
    s_rx.head = 0;
    s_rx.tail = 0;
    s_rx.last_rx_ms = 0;
    uart_init(HAL_UART_INDEX, HAL_UART_BAUDRATE, HAL_UART_TX, HAL_UART_RX);
    uart_rx_interrupt(HAL_UART_INDEX, 1);
}

void hal_uart_callback(void)
{
    uint8 byte;
    while (uart_query_byte(HAL_UART_INDEX, &byte)) {
        s_rx.data[s_rx.head] = byte;
        s_rx.head = (s_rx.head + 1) % BUFFER_SIZE;
        if (s_rx.head == s_rx.tail) {
            s_rx.tail = (s_rx.tail + 1) % BUFFER_SIZE;
        }
        s_rx.last_rx_ms = hal_tick_get();
    }
}

uint16 hal_uart_read(uint8 *buf, uint16 max_len)
{
    if (!buf || !max_len) return 0;

    __disable_irq();
    uint16 head_snapshot = s_rx.head;
    uint16 tail_snapshot = s_rx.tail;
    __enable_irq();

    if (head_snapshot == tail_snapshot) return 0;

    /* 从最新数据倒序读，再翻转使最旧数据在 buf[0] */
    uint16 len = 0;
    for (uint16 idx = (head_snapshot + BUFFER_SIZE - 1) % BUFFER_SIZE;
         idx != (tail_snapshot + BUFFER_SIZE - 1) % BUFFER_SIZE && len < max_len;
         idx = (idx + BUFFER_SIZE - 1) % BUFFER_SIZE) {
        buf[len++] = s_rx.data[idx];
    }

    for (uint16 i = 0; i < len / 2; i++) {
        uint8 tmp = buf[i];
        buf[i] = buf[len - 1 - i];
        buf[len - 1 - i] = tmp;
    }

    __disable_irq();
    s_rx.tail = head_snapshot;
    __enable_irq();

    return len;
}

void hal_uart_write(const uint8 *data, uint16 len)
{
    if (!data || !len) return;
    uart_write_buffer(HAL_UART_INDEX, data, len);
}
