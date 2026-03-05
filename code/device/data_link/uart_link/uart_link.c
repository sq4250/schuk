#include "uart_link.h"
#include "zf_common_fifo.h"
#include <string.h>

// UART 需要的内部数据，存储在 data_link_t 的 obj_data 中
typedef struct {
    uart_index_enum uart_index;
    
    // 如果启用了中断接收，可以使用 FIFO 缓冲
    fifo_struct     rx_fifo;
    uint8_t         rx_buffer[64];
} uart_link_data_t;


static uint8_t uart_link_init_internal(void *obj_data)
{
    // 实际的硬件初始化在 uart_link_init 外层函数中已经完成
    // 这里只需要做一些软件层的初始化，比如清空 FIFO
    uart_link_data_t *uart_data = (uart_link_data_t *)obj_data;
    fifo_init(&uart_data->rx_fifo, FIFO_DATA_8BIT, uart_data->rx_buffer, sizeof(uart_data->rx_buffer));
    return 1;
}

static uint32_t uart_link_send(void *obj_data, const uint8_t *buff, uint32_t len)
{
    uart_link_data_t *uart_data = (uart_link_data_t *)obj_data;
    uart_write_buffer(uart_data->uart_index, buff, len);
    return len;
}

static uint32_t uart_link_read(void *obj_data, uint8_t *buff, uint32_t len)
{
    uart_link_data_t *uart_data = (uart_link_data_t *)obj_data;
    
    // 如果想要无阻塞读取数据：
    // 从 FIFO 中读取数据
    uint32_t read_len = len;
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

data_link_t uart_link_init(
    uart_index_enum  uart_index,
    uint32_t         baud_rate,
    uart_tx_pin_enum tx_pin,
    uart_rx_pin_enum rx_pin
)
{
    data_link_t link;
    memset(&link, 0, sizeof(data_link_t));

    uart_link_data_t *uart_data = (uart_link_data_t *)link.obj_data;
    uart_data->uart_index = uart_index;
    
    // 初始化物理硬件
    uart_init(uart_index, baud_rate, tx_pin, rx_pin);
    // 开启中断
    uart_rx_interrupt(uart_index, 1);

    // 绑定多态接口
    data_link_init(&link, &uart_ops);
    
    return link;
}

