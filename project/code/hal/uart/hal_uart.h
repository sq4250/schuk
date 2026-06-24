#pragma once

#include "zf_common_typedef.h"

#ifdef __cplusplus
extern "C" {
#endif

void hal_uart_init(void);
void hal_uart_callback(void);
uint16  hal_uart_read(uint8 *buf, uint16 max_len);
void hal_uart_write(const uint8 *data, uint16 len);

#ifdef __cplusplus
}
#endif
