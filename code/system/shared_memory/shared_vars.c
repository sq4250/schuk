// shared_vars.c - 共享变量定义
#include "shared_var.h"

// ======================== 共享变量定义 ========================
// 所有共享变量集中在此定义

// 测试用变量
SHARED_VAR(uint32, g_ping_pong, 0u);
SHARED_VAR(uint32, g_counter, 0u);
SHARED_VAR(uint8, g_flag, 0u);

// 可以添加更多共享变量
// SHARED_VAR(uint32, g_your_var, 0u);
