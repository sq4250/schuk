#include "uart_link.h"
#include <string.h>

static void uart_link_rx_isr(void *obj_data)
{
    uart_link_data_t *uart_data = (uart_link_data_t *)obj_data;
    uint8 data;

    if ((NULL == uart_data) || (!uart_query_byte(uart_data->uart_index, &data)))
    {
        return;
    }

    fifo_write_buffer(&uart_data->rx_fifo, &data, 1);
}

static int32 uart_link_get_uart_index(const void *obj_data)
{
    const uart_link_data_t *uart_data = (const uart_link_data_t *)obj_data;
    return (NULL == uart_data) ? (-1) : (int32)uart_data->uart_index;
}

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
    uart_data->baud_rate = init_cfg->baud_rate;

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

static const data_link_ops_t uart_ops = {
    .init      = uart_link_init_internal,
    .send      = uart_link_send,
    .read      = uart_link_read,
    .rx_isr    = uart_link_rx_isr,
    .get_uart_index = uart_link_get_uart_index
};

const data_link_ops_t *uart_link_get_ops(void)
{
    return &uart_ops;
}

