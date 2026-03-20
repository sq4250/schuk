// shared_vars.h - 共享变量声明
#ifndef _SHARED_VARS_H_
#define _SHARED_VARS_H_

#include "shared_var.h"

// ======================== 共享变量声明 ========================
// 定义在shared_vars.c中

// 测试用变量
SHARED_VAR_EXTERN(uint32, g_ping_pong);
SHARED_VAR_EXTERN(uint32, g_counter);
SHARED_VAR_EXTERN(uint8, g_flag);

#endif

