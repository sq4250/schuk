#ifndef _PRINTF_REDIRECT_H_
#define _PRINTF_REDIRECT_H_

#include "data_link.h"
#include "zf_driver_uart.h"

// 绑定UART通道
void printf_redirect_bind(data_link_t *channel, uart_index_enum uart_index);

// 写入数据
uint32 printf_redirect_write(const uint8 *buf, uint32 len);

#endif
