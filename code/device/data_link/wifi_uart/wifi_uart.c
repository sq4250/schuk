#include "wifi_uart.h"
#include "zf_driver_delay.h"

static void wifi_uart_rx_isr(void *obj_data)
{
    wifi_uart_ctx_t *ctx = (wifi_uart_ctx_t *)obj_data;

    if ((NULL == ctx) || (!uart_query_byte(ctx->uart_index, &ctx->temp_data)))
    {
        return;
    }

    fifo_write_buffer(&ctx->fifo, &ctx->temp_data, 1);
}

static int32 wifi_uart_get_uart_index(const void *obj_data)
{
    const wifi_uart_ctx_t *ctx = (const wifi_uart_ctx_t *)obj_data;
    return (NULL == ctx) ? (-1) : (int32)ctx->uart_index;
}

// ============================================================================
// VTable 实现
// ============================================================================
static uint8 wifi_uart_vtable_init(void *obj_data, const void *cfg)
{
    wifi_uart_ctx_t *ctx = (wifi_uart_ctx_t *)obj_data;
    const wifi_uart_config_t *init_cfg = (const wifi_uart_config_t *)cfg;

    if (NULL == init_cfg)
    {
        return 1;
    }

    ctx->uart_index = init_cfg->uart_index;
    ctx->baud_rate  = init_cfg->baud_rate;
    ctx->tx_pin     = init_cfg->tx_pin;
    ctx->rx_pin     = init_cfg->rx_pin;
    ctx->rts_pin    = init_cfg->rts_pin;

    fifo_init(&ctx->fifo, FIFO_DATA_8BIT, ctx->buffer, WIFI_UART_BUFFER_SIZE);
    set_wireless_type(WIFI_UART, NULL);
    gpio_init(ctx->rts_pin, GPI, 1, GPI_PULL_UP);
    uart_init(ctx->uart_index, ctx->baud_rate, ctx->tx_pin, ctx->rx_pin);
    uart_rx_interrupt(ctx->uart_index, 1);

    return 0;
}

static uint32 wifi_uart_vtable_send(void *obj_data, const uint8 *buff, uint32 len)
{
    wifi_uart_ctx_t *ctx = (wifi_uart_ctx_t *)obj_data;
    uint16 time_count = 0;
    uint32 original_len = len;

    while (0 != len) {
        if (!gpio_get_level(ctx->rts_pin)) {
            if (30 <= len) {
                uart_write_buffer(ctx->uart_index, buff, 30);
                buff += 30;
                len  -= 30;
                time_count = 0;
            } else {
                uart_write_buffer(ctx->uart_index, buff, len);
                len = 0;
                break;
            }
        } else {
            if (WIFI_UART_TIMEOUT_COUNT <= (++time_count)) break;
            system_delay_ms(1);
        }
    }
    return original_len - len;
}

static uint32 wifi_uart_vtable_read(void *obj_data, uint8 *buff, uint32 len)
{
    wifi_uart_ctx_t *ctx = (wifi_uart_ctx_t *)obj_data;
    uint32 data_len = len;
    fifo_read_buffer(&ctx->fifo, buff, &data_len, FIFO_READ_AND_CLEAN);
    return data_len;
}

static const data_link_ops_t wifi_uart_ops = {
    .init      = wifi_uart_vtable_init,
    .send      = wifi_uart_vtable_send,
    .read      = wifi_uart_vtable_read,
    .rx_isr    = wifi_uart_rx_isr,
    .get_uart_index = wifi_uart_get_uart_index
};

const data_link_ops_t *wifi_uart_get_ops(void)
{
    return &wifi_uart_ops;
}
