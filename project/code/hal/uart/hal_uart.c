#include "hal_uart.h"

#define MAX_CH  4   /* GCS + CAR + IMG_A + IMG_B */
#define MAX_CB  4

typedef struct {
    uart_index_enum idx;
    uart_cb_t       cb[MAX_CB];
    uint8           n_cb;
} uart_ch_t;

static uart_ch_t s_ch[MAX_CH];

void uart_init_ch(uint8 ch, uart_index_enum idx, uint32 baud,
                  uart_tx_pin_enum tx, uart_rx_pin_enum rx) {
    if (ch >= MAX_CH) return;
    s_ch[ch].idx  = idx;
    s_ch[ch].n_cb = 0;
    uart_init(idx, baud, tx, rx);
    uart_rx_interrupt(idx, 1);
}

void uart_ch_bind(uint8 ch, uart_index_enum idx) {
    if (ch >= MAX_CH) return;
    s_ch[ch].idx = idx;
}

void uart_cb_add(uint8 ch, uart_cb_t cb) {
    if (ch >= MAX_CH) return;
    uart_ch_t *c = &s_ch[ch];
    if (c->n_cb < MAX_CB) c->cb[c->n_cb++] = cb;
}

void uart_isr(uint8 ch) {
    if (ch >= MAX_CH) return;
    uart_ch_t *c = &s_ch[ch];
    uint8 byte;
    while (uart_query_byte(c->idx, &byte))
        for (uint8 i = 0; i < c->n_cb; i++)
            c->cb[i](byte);
}

void uart_write(uint8 ch, const uint8 *data, uint16 len) {
    if (ch >= MAX_CH || !data || !len) return;
    uart_write_buffer(s_ch[ch].idx, data, len);
}
