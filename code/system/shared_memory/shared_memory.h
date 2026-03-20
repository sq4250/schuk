#ifndef _SHARED_MEMORY_H_
#define _SHARED_MEMORY_H_

#include "zf_common_typedef.h"

// 共享内存写入（32位，带缓存同步）
void shared_mem_write_u32(volatile uint32 *addr, uint32 value);

// 共享内存读取（32位，带缓存同步）
uint32 shared_mem_read_u32(volatile uint32 *addr);

// 共享内存写入（8位，带缓存同步）
void shared_mem_write_u8(volatile uint8 *addr, uint8 value);

// 共享内存读取（8位，带缓存同步）
uint8 shared_mem_read_u8(volatile uint8 *addr);

#endif

