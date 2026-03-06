#include "wireless_uart.h"
#include "zf_common_fifo.h"
#include "zf_driver_gpio.h"
#include "zf_driver_uart.h"
#include "zf_driver_delay.h"
#include "zf_device_type.h"

// ============================================================================
// 常量
// ============================================================================
#define WIRELESS_UART_BUFFER_SIZE       (64)
#define WIRELESS_UART_TIMEOUT_COUNT     (500)

// ============================================================================
// 私有上下文结构，存放在 data_link_t 的 obj_data 内存池中
// ============================================================================
typedef struct {
    uart_index_enum  uart_index;
    uint32_t         baud_rate;
    uart_tx_pin_enum tx_pin;
    uart_rx_pin_enum rx_pin;
    uint32_t         rts_pin;
    fifo_struct      fifo;
    uint8_t          buffer[WIRELESS_UART_BUFFER_SIZE];
    uint8_t          temp_data;
} wireless_uart_ctx_t;

// ISR 中断句柄引用
static data_link_t *s_active_link = NULL;

// ============================================================================
// 硬件中断回调：接收 UART 中断的单字节
// ============================================================================
void wireless_uart_callback(void)
{
    if (s_active_link) {
        wireless_uart_ctx_t *ctx = (wireless_uart_ctx_t *)s_active_link->obj_data;
        uart_query_byte(ctx->uart_index, &ctx->temp_data);
        if (s_active_link->rx_cb) {
            s_active_link->rx_cb(ctx->temp_data);
        } else {
            fifo_write_buffer(&ctx->fifo, &ctx->temp_data, 1);
        }
    }
}

// ============================================================================
// VTable 实现
// ============================================================================
static uint8_t wireless_uart_vtable_init(void *obj_data)
{
    wireless_uart_ctx_t *ctx = (wireless_uart_ctx_t *)obj_data;
    fifo_init(&ctx->fifo, FIFO_DATA_8BIT, ctx->buffer, WIRELESS_UART_BUFFER_SIZE);
    set_wireless_type(WIRELESS_UART, wireless_uart_callback);
    gpio_init(ctx->rts_pin, GPI, 1, GPI_PULL_UP);
    uart_init(ctx->uart_index, ctx->baud_rate, ctx->tx_pin, ctx->rx_pin);
    uart_rx_interrupt(ctx->uart_index, 1);
    return 0;
}

static uint32_t wireless_uart_vtable_send(void *obj_data, const uint8_t *buff, uint32_t len)
{
    wireless_uart_ctx_t *ctx = (wireless_uart_ctx_t *)obj_data;
    uint16_t time_count = 0;
    uint32_t original_len = len;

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
            if (WIRELESS_UART_TIMEOUT_COUNT <= (++time_count)) break;
            system_delay_ms(1);
        }
    }
    return original_len - len;
}

static uint32_t wireless_uart_vtable_read(void *obj_data, uint8_t *buff, uint32_t len)
{
    wireless_uart_ctx_t *ctx = (wireless_uart_ctx_t *)obj_data;
    uint32 data_len = len;
    fifo_read_buffer(&ctx->fifo, buff, &data_len, FIFO_READ_AND_CLEAN);
    return data_len;
}

static void wireless_uart_vtable_set_rx_cb(void *obj_data, link_rx_callback_t cb)
{
    (void)obj_data;
    if (s_active_link) s_active_link->rx_cb = cb;
}

static const data_link_ops_t wireless_uart_ops = {
    .init      = wireless_uart_vtable_init,
    .send      = wireless_uart_vtable_send,
    .read      = wireless_uart_vtable_read,
    .set_rx_cb = wireless_uart_vtable_set_rx_cb
};

// ============================================================================
// 工厂方法：与 motor_init / imu_init 统一的接口，返回 data_link_t 值
// ============================================================================
data_link_t wireless_uart_init(
    uart_index_enum  uart_index,
    uint32_t         baud_rate,
    uart_tx_pin_enum tx_pin,
    uart_rx_pin_enum rx_pin,
    uint32_t         rts_pin)
{
    data_link_t link = {0};
    link.ops = &wireless_uart_ops;

    wireless_uart_ctx_t *ctx = (wireless_uart_ctx_t *)link.obj_data;
    ctx->uart_index = uart_index;
    ctx->baud_rate  = baud_rate;
    ctx->tx_pin     = tx_pin;
    ctx->rx_pin     = rx_pin;
    ctx->rts_pin    = rts_pin;

    s_active_link = &link;
    data_link_init(&link, link.ops);

    return link;
}
