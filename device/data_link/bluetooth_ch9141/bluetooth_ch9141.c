#include "bluetooth_ch9141.h"
#include "zf_common_typedef.h"
#include "zf_driver_delay.h"

// 为了给底层的无参 ISR 中断使用，在 C 文件内部保存最后一次初始化的活跃连接句柄
static ch9141_ctx_t *s_active_ctx = NULL;
static link_rx_callback_t s_rx_cb = NULL;

//-------------------------------------------------------------------------------------------------------------------
// 硬件中断回调函数，接收从 ZFM uart2 抛出的单字节
//-------------------------------------------------------------------------------------------------------------------
void bluetooth_ch9141_uart_callback(void)
{
    if (s_active_ctx) {
        uart_query_byte(s_active_ctx->uart_index, &s_active_ctx->temp_data);
        
        // 如果上层注入了单字节解包回调 (例如 receiver_byte_handler)，则直接走短路通道喂给上层解析
        // 否则存入 FIFO 等待主循环拉取 (兼容 read() 操作)
        if (s_rx_cb) {
            s_rx_cb(s_active_ctx->temp_data);
        } else {
            fifo_write_buffer(&s_active_ctx->fifo, &s_active_ctx->temp_data, 1);
        }
    }
}

//-------------------------------------------------------------------------------------------------------------------
// VTable 接口实现
//-------------------------------------------------------------------------------------------------------------------
static uint8 ch9141_init(void *obj_data, const void *cfg)
{
    ch9141_ctx_t *ctx = (ch9141_ctx_t *)obj_data;
    const ch9141_config_t *init_cfg = (const ch9141_config_t *)cfg;

    if (NULL == init_cfg)
    {
        return 1;
    }

    ctx->uart_index = init_cfg->uart_index;
    ctx->baud_rate  = init_cfg->baud_rate;
    ctx->tx_pin     = init_cfg->tx_pin;
    ctx->rx_pin     = init_cfg->rx_pin;
    ctx->rts_pin    = init_cfg->rts_pin;
    
    // 原地初始化 FIFO 到对象上下文中
    fifo_init(&ctx->fifo, FIFO_DATA_8BIT, ctx->buffer, BLUETOOTH_CH9141_BUFFER_SIZE);
    
    // 注册硬件配置
    set_wireless_type(BLUETOOTH_CH9141, bluetooth_ch9141_uart_callback);
    gpio_init(ctx->rts_pin, GPI, 1, GPI_PULL_UP);
    uart_init(ctx->uart_index, ctx->baud_rate, ctx->tx_pin, ctx->rx_pin);
    uart_rx_interrupt(ctx->uart_index, 1);

    s_active_ctx = ctx;
    s_rx_cb = NULL;
    
    return 0;
}

static uint32 ch9141_send(void *obj_data, const uint8 *buff, uint32 len)
{
    ch9141_ctx_t *ctx = (ch9141_ctx_t *)obj_data;
    uint16 time_count = 0;
    uint32 original_len = len;

    while(0 != len)
    {
        if(!gpio_get_level(ctx->rts_pin)) 
        {
            if(30 <= len)
            {
                uart_write_buffer(ctx->uart_index, buff, 30);
                buff += 30;
                len -= 30;
                time_count = 0;
            }
            else
            {
                uart_write_buffer(ctx->uart_index, buff, len);
                len = 0;
                break;
            }
        }
        else
        {
            if(BLUETOOTH_CH9141_TIMEOUT_COUNT <= (++ time_count))
            {
                break;
            }
            system_delay_ms(1);
        }
    }
    return original_len - len;
}

static uint32 ch9141_read(void *obj_data, uint8 *buff, uint32 len)
{
    ch9141_ctx_t *ctx = (ch9141_ctx_t *)obj_data;
    uint32 data_len = len;
    fifo_read_buffer(&ctx->fifo, buff, &data_len, FIFO_READ_AND_CLEAN);
    return data_len;
}

static void ch9141_set_rx_cb(void *obj_data, link_rx_callback_t cb)
{
    (void)obj_data;
    s_rx_cb = cb;
}

// ============================================================================
// 私有的 VTable
// ============================================================================
static const data_link_ops_t bluetooth_ch9141_ops = {
    .init      = ch9141_init,
    .send      = ch9141_send,
    .read      = ch9141_read,
    .set_rx_cb = ch9141_set_rx_cb
};

const data_link_ops_t *bluetooth_ch9141_get_ops(void)
{
    return &bluetooth_ch9141_ops;
}
