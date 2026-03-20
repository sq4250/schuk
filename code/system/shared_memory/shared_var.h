#ifndef _SHARED_VAR_H_
#define _SHARED_VAR_H_

#include "zf_common_typedef.h"

// ======================== 共享变量定义宏 ========================
// 在共享内存段定义变量
#define SHARED_VAR(type, name, init_val) \
    _Pragma("location = \".system_shared_data\"") \
    volatile type name = init_val

// 声明共享变量（用于头文件）
#define SHARED_VAR_EXTERN(type, name) \
    extern volatile type name

// ======================== 共享变量访问接口 ========================
// 写入32位共享变量
#define shared_write_u32(var, val)  shared_mem_write_u32(&(var), (val))

// 读取32位共享变量
#define shared_read_u32(var)        shared_mem_read_u32(&(var))

// 写入8位共享变量
#define shared_write_u8(var, val)   shared_mem_write_u8(&(var), (val))

// 读取8位共享变量
#define shared_read_u8(var)         shared_mem_read_u8(&(var))

// ======================== 底层函数声明 ========================
void shared_mem_write_u32(volatile uint32 *addr, uint32 value);
uint32 shared_mem_read_u32(volatile uint32 *addr);
void shared_mem_write_u8(volatile uint8 *addr, uint8 value);
uint8 shared_mem_read_u8(volatile uint8 *addr);

#endif
