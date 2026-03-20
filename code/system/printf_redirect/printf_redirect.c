#include "printf_redirect.h"

#include <stdio.h>
#include "zf_driver_uart.h"
#include "uart_link.h"
#include "ipc/cy_ipc_sema.h"

// ======================== 配置 ========================
#define UART_SEMA_NUM (15u)

// ======================== 私有变量 ========================
static data_link_t *s_channel = NULL;
static uart_index_enum s_uart_index = UART_0;

// ======================== 硬件互斥 ========================
// 注意：IPC信号量需要在ipc_communicate_init之后才能使用
// 如果在初始化阶段使用会导致卡死，因此暂时禁用
static inline void uart_lock(void)
{
    // TODO: 需要确保IPC系统已初始化后再启用
}

static inline void uart_unlock(void)
{
    // TODO: 需要确保IPC系统已初始化后再启用
}

// ======================== 内部实现 ========================
static void sync_uart_config(data_link_t *channel)
{
    uart_link_data_t *uart_data;

    if (!channel || channel->ops != uart_link_get_ops())
    {
        return;
    }

    uart_data = (uart_link_data_t *)channel->obj_data;
    s_uart_index = uart_data->uart_index;
}

static uint32 write_to_uart(const uint8 *buf, uint32 len)
{
    if (!buf || !len)
    {
        return 0;
    }

    uart_lock();

    if (s_channel)
    {
        len = data_link_send(s_channel, buf, len);
    }
    else
    {
        uart_write_buffer(s_uart_index, buf, len);
    }

    uart_unlock();
    return len;
}

// ======================== 公共接口 ========================
void printf_redirect_bind(data_link_t *channel, uart_index_enum uart_index)
{
    s_channel = channel;
    s_uart_index = uart_index;

    if (channel)
    {
        sync_uart_config(channel);
    }
}

uint32 printf_redirect_write(const uint8 *buf, uint32 len)
{
    return write_to_uart(buf, len);
}

// ======================== 标准库重定向 ========================
int fputc(int ch, void *stream)
{
    uint8 c = (uint8)ch;
    (void)stream;
    printf_redirect_write(&c, 1);
    return ch;
}

int _write(int fd, char *buf, int len)
{
    (void)fd;
    return (len > 0) ? (int)printf_redirect_write((uint8 *)buf, (uint32)len) : 0;
}

int __write(int fd, const void *buf, unsigned int len)
{
    return _write(fd, (char *)buf, (int)len);
}

int fgetc(void *f)
{
    uint8 buf;
    (void)f;

    if (s_channel && data_link_read(s_channel, &buf, 1))
    {
        return buf;
    }

    return -1;
}
