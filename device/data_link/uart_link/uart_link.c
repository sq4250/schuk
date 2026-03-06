#include "uart_link.h"
#include "zf_common_typedef.h"
#include "zf_common_fifo.h"
#include <string.h>

// UART 需要的内部数据，存储在 data_link_t 的 obj_data 中
typedef struct {
    uart_index_enum uart_index;
    
    // 如果启用了中断接收，可以使用 FIFO 缓冲
    fifo_struct     rx_fifo;
    uint8           rx_buffer[64];
} uart_link_data_t;


static uint8 uart_link_init_internal(void *obj_data, const void *cfg)
{
    // 通过 data_link_init(..., cfg) 进入这里，完成 UART 链路初始化
    uart_link_data_t *uart_data = (uart_link_data_t *)obj_data;
    const uart_link_config_t *init_cfg = (const uart_link_config_t *)cfg;

    if (NULL == init_cfg)
    {
        return 1;
    }

    uart_data->uart_index = init_cfg->uart_index;

    // 初始化物理硬件
    uart_init(init_cfg->uart_index, init_cfg->baud_rate, init_cfg->tx_pin, init_cfg->rx_pin);
    // 开启中断
    uart_rx_interrupt(init_cfg->uart_index, 1);

    fifo_init(&uart_data->rx_fifo, FIFO_DATA_8BIT, uart_data->rx_buffer, sizeof(uart_data->rx_buffer));
    return 0;
}

static uint32 uart_link_send(void *obj_data, const uint8 *buff, uint32 len)
{
    uart_link_data_t *uart_data = (uart_link_data_t *)obj_data;
    uart_write_buffer(uart_data->uart_index, buff, len);
    return len;
}

static uint32 uart_link_read(void *obj_data, uint8 *buff, uint32 len)
{
    uart_link_data_t *uart_data = (uart_link_data_t *)obj_data;
    
    // 如果想要无阻塞读取数据：
    // 从 FIFO 中读取数据
    uint32 read_len = len;
    fifo_read_buffer(&uart_data->rx_fifo, buff, &read_len, FIFO_READ_AND_CLEAN);
    
    return read_len;
}

static void uart_link_set_rx_cb(void *obj_data, link_rx_callback_t cb)
{
    // data_link.c 中统一管理回传回调，这里不需要特别处理
}

static const data_link_ops_t uart_ops = {
    .init      = uart_link_init_internal,
    .send      = uart_link_send,
    .read      = uart_link_read,
    .set_rx_cb = uart_link_set_rx_cb
};

const data_link_ops_t *uart_link_get_ops(void)
{
    return &uart_ops;
}

