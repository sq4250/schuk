#include "bluetooth_ch9141.h"
#include "zf_common_debug.h"
#include "zf_common_fifo.h"
#include "zf_driver_gpio.h"
#include "zf_driver_uart.h"
#include "zf_driver_delay.h"
#include "zf_device_type.h"

// ============================================================================
// 驱动相关的常量配置
// ============================================================================
#define BLUETOOTH_CH9141_BUFFER_SIZE        (64)
#define BLUETOOTH_CH9141_TIMEOUT_COUNT      (500)

// ============================================================================
// 私有上下文结构，存放在 data_link_t 的 obj_data 内存池中
// 消灭了原始代码里裸露全局变量的风险
// ============================================================================
typedef struct {
    uart_index_enum  uart_index;
    uint32_t         baud_rate;
    uart_tx_pin_enum tx_pin;
    uart_rx_pin_enum rx_pin;
    uint32_t         rts_pin;
    fifo_struct      fifo;
    uint8_t          buffer[BLUETOOTH_CH9141_BUFFER_SIZE];
    uint8_t          temp_data;
} ch9141_ctx_t;

// 为了给底层的无参 ISR 中断使用，在 C 文件内部保存最后一次初始化的活跃连接句柄
static data_link_t *s_active_link = NULL;

//-------------------------------------------------------------------------------------------------------------------
// 硬件中断回调函数，接收从 ZFM uart2 抛出的单字节
//-------------------------------------------------------------------------------------------------------------------
void bluetooth_ch9141_uart_callback(void)
{
    if (s_active_link) {
        ch9141_ctx_t *ctx = (ch9141_ctx_t *)s_active_link->obj_data;
        uart_query_byte(ctx->uart_index, &ctx->temp_data);
        
        // 如果上层注入了单字节解包回调 (例如 receiver_byte_handler)，则直接走短路通道喂给上层解析
        // 否则存入 FIFO 等待主循环拉取 (兼容 read() 操作)
        if (s_active_link->rx_cb) {
            s_active_link->rx_cb(ctx->temp_data);
        } else {
            fifo_write_buffer(&ctx->fifo, &ctx->temp_data, 1);
        }
    }
}

//-------------------------------------------------------------------------------------------------------------------
// VTable 接口实现
//-------------------------------------------------------------------------------------------------------------------
static uint8_t ch9141_init(void *obj_data)
{
    ch9141_ctx_t *ctx = (ch9141_ctx_t *)obj_data;
    
    // 原地初始化 FIFO 到对象上下文中
    fifo_init(&ctx->fifo, FIFO_DATA_8BIT, ctx->buffer, BLUETOOTH_CH9141_BUFFER_SIZE);
    
    // 注册硬件配置
    set_wireless_type(BLUETOOTH_CH9141, bluetooth_ch9141_uart_callback);
    gpio_init(ctx->rts_pin, GPI, 1, GPI_PULL_UP);
    uart_init(ctx->uart_index, ctx->baud_rate, ctx->tx_pin, ctx->rx_pin);
    uart_rx_interrupt(ctx->uart_index, 1);
    
    return 0;
}

static uint32_t ch9141_send(void *obj_data, const uint8_t *buff, uint32_t len)
{
    ch9141_ctx_t *ctx = (ch9141_ctx_t *)obj_data;
    uint16_t time_count = 0;
    uint32_t original_len = len;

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

static uint32_t ch9141_read(void *obj_data, uint8_t *buff, uint32_t len)
{
    ch9141_ctx_t *ctx = (ch9141_ctx_t *)obj_data;
    uint32 data_len = len;
    fifo_read_buffer(&ctx->fifo, buff, &data_len, FIFO_READ_AND_CLEAN);
    return data_len;
}

static void ch9141_set_rx_cb(void *obj_data, link_rx_callback_t cb)
{
    (void)obj_data;
    (void)cb;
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

// ============================================================================
// 工厂方法：与 motor_init / imu_init 统一的接口，返回 data_link_t 值
// ============================================================================
data_link_t bluetooth_ch9141_init(
    uart_index_enum  uart_index,
    uint32_t         baud_rate,
    uart_tx_pin_enum tx_pin,
    uart_rx_pin_enum rx_pin,
    uint32_t         rts_pin)
{
    data_link_t link = {0};
    link.ops = &bluetooth_ch9141_ops;

    // 将引脚参数写入 obj_data 内嵌的上下文
    ch9141_ctx_t *ctx = (ch9141_ctx_t *)link.obj_data;
    ctx->uart_index = uart_index;
    ctx->baud_rate  = baud_rate;
    ctx->tx_pin     = tx_pin;
    ctx->rx_pin     = rx_pin;
    ctx->rts_pin    = rts_pin;

    // 保存引用供 ISR 使用，并立即初始化硬件
    s_active_link = &link;
    data_link_init(&link, link.ops);

    return link;
}
