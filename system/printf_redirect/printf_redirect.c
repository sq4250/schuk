#include "printf_redirect.h"
#include "zf_common_debug.h"
#include "zf_driver_uart.h"

// 记录当前被挂载用于 printf/scanf 标准输入输出的底层物理通道
data_link_t *g_printf_channel = NULL;

void printf_redirect_bind(data_link_t *channel)
{
    g_printf_channel = channel;
}

//-------------------------------------------------------------------------------------------------------------------
//  函数简介      重定向 printf 到 动态绑定的多态通信端口 (Newlib / Microlib 共通)
//  备注信息      无论是通过 fputc 还是 _write 最终都经过通用通道发射
//-------------------------------------------------------------------------------------------------------------------
#if defined(__ICCARM__)
int fputc(int ch, void *stream)
#else
int fputc(int ch, FILE *stream)
#endif
{
    (void)stream;
    if (g_printf_channel)
    {
        uint8_t c = (uint8_t)ch;
        data_link_send(g_printf_channel, &c, 1);
    }
    else
    {
        uint8_t c = (uint8_t)ch;
        uart_write_buffer(DEBUG_UART_INDEX, &c, 1);
    }
    return ch;
}

int _write(int fd, char *buf, int len)
{
    (void)fd;
    if (g_printf_channel)
    {
        data_link_send(g_printf_channel, (const uint8_t *)buf, len);
    }
    else
    {
        uart_write_buffer(DEBUG_UART_INDEX, (const uint8_t *)buf, (uint32_t)len);
    }
    return len;
}

//-------------------------------------------------------------------------------------------------------------------
//  函数简介      重定向 scanf 到 动态通信端口
//-------------------------------------------------------------------------------------------------------------------
#if defined(__ICCARM__)
int fgetc(void *f)
#else
int fgetc(FILE *f)
#endif
{
    (void)f;
    uint8_t buf = 0;
    if (g_printf_channel)
    {
        uint32_t rd = data_link_read(g_printf_channel, &buf, 1);
        if (rd == 0) return -1;
    }
    return buf;
}
