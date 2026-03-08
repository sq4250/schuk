#include "printf_redirect.h"
#include <stdio.h>
#include "platform.h"
#include "zf_driver_uart.h"
#include "uart_link.h"

// 当前绑定的数据链路
static data_link_t *g_printf_channel = NULL;
// 未绑定 data_link 时的回退串口
static uart_index_enum g_printf_uart_index = UART_0;

static uint8 printf_redirect_sync_uart(data_link_t *channel)
{
    if ((NULL == channel) || (channel->ops != uart_link_get_ops()))
    {
        return 0;
    }

    uart_link_data_t *uart_data = (uart_link_data_t *)channel->obj_data;
    g_printf_uart_index = uart_data->uart_index;
    return 1;
}

static int printf_redirect_write_bytes(const uint8 *buf, uint32 len)
{
    if ((NULL == buf) || (0 == len))
    {
        return 0;
    }

    if (g_printf_channel)
    {
        return (int)data_link_send(g_printf_channel, buf, len);
    }

    uart_write_buffer(g_printf_uart_index, buf, len);
    return (int)len;
}

void printf_redirect_bind(data_link_t *channel)
{
    g_printf_channel = channel;
    (void)printf_redirect_sync_uart(channel);
}

#if defined(ZF_PLATFORM_CYT4BB7) || defined(__ICCARM__)
int fputc(int ch, void *stream)
#else
int fputc(int ch, FILE *stream)
#endif
{
    (void)stream;

    uint8 c = (uint8)ch;
    (void)printf_redirect_write_bytes(&c, 1);
    return ch;
}

int _write(int fd, char *buf, int len)
{
    (void)fd;

    if (len <= 0)
    {
        return 0;
    }

    return printf_redirect_write_bytes((const uint8 *)buf, (uint32)len);
}

#if defined(ZF_PLATFORM_CYT4BB7)
// IAR DLIB 走 __write，这里统一转发到 _write
int __write(int fd, const void *buf, unsigned int len)
{
    return _write(fd, (char *)buf, (int)len);
}
#endif

#if defined(ZF_PLATFORM_CYT4BB7) || defined(__ICCARM__)
int fgetc(void *f)
#else
int fgetc(FILE *f)
#endif
{
    (void)f;
    uint8 buf = 0;
    if (g_printf_channel)
    {
        uint32 rd = data_link_read(g_printf_channel, &buf, 1);
        if (0 == rd)
        {
            return -1;
        }
    }

    return buf;
}
