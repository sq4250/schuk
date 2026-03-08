#ifndef _PRINTF_REDIRECT_H_
#define _PRINTF_REDIRECT_H_

#include "data_link.h"

// ============================================================================
// Printf / Scanf 动态重定向层
// ============================================================================

// 初始化（或动态切换）printf 的底层通信通道
void printf_redirect_bind(data_link_t *channel);

#endif // _PRINTF_REDIRECT_H_
