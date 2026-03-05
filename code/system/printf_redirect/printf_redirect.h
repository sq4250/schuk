#ifndef _PRINTF_REDIRECT_H_
#define _PRINTF_REDIRECT_H_

#include "zf_common_debug.h"
#include "data_link.h"

// ============================================================================
// Printf / Scanf 动态重定向层
// ============================================================================

// 应用程序可以在 runtime 时刻更改此指针，实现实时无缝切换打印目标通道
extern data_link_t *g_printf_channel;

// 初始化（或动态切换）printf 的底层通信通道
void printf_redirect_bind(data_link_t *channel);

#endif // _PRINTF_REDIRECT_H_
