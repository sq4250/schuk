#ifndef _SHARED_MEMORY_H_
#define _SHARED_MEMORY_H_

#include <stdbool.h>

#include "zf_common_typedef.h"

#define SHARED_MEM_CACHE_LINE_SIZE_VALUE 32
#define SHARED_MEM_CACHE_LINE_SIZE ((uint32)SHARED_MEM_CACHE_LINE_SIZE_VALUE)

// 三缓冲共享内存读取（最小延迟，无数据撕裂，单生产者-单消费者）
bool shared_mem_read_triple_buffer(volatile uint32 *write_idx_addr,
                                   volatile uint32 *latest_idx_addr,
                                   volatile uint32 *read_idx_addr,
                                   const volatile void *buffer0_addr,
                                   const volatile void *buffer1_addr,
                                   const volatile void *buffer2_addr,
                                   void *dst,
                                   uint32 size);

// 三缓冲共享内存写入（最小延迟，无数据撕裂，单生产者-单消费者）
void shared_mem_write_triple_buffer(volatile uint32 *write_idx_addr,
                                    volatile uint32 *latest_idx_addr,
                                    volatile uint32 *read_idx_addr,
                                    volatile void *buffer0_addr,
                                    volatile void *buffer1_addr,
                                    volatile void *buffer2_addr,
                                    const void *src,
                                    uint32 size);

#define SHARED_MEM_STRINGIFY_IMPL(x) #x
#define SHARED_MEM_STRINGIFY(x) SHARED_MEM_STRINGIFY_IMPL(x)
#define SHARED_MEM_DATA_ALIGNMENT_PRAGMA \
    SHARED_MEM_STRINGIFY(data_alignment=SHARED_MEM_CACHE_LINE_SIZE_VALUE)

#define SHARED_MEM_ALIGN_UP(size, align) \
    ((((uint32)(size)) + ((uint32)(align) - 1u)) & ~((uint32)(align) - 1u))

// 在模块头文件里声明三缓冲共享对象接口
#define SHARED_MEMORY_DECLARE(type, name) \
    bool shared_##name##_read(type *out_value); \
    void shared_##name##_write(const type *value)

// 在某个 .c 文件里定义三缓冲共享对象实体与访问函数
// 每个共享对象独占 cache line，避免不同共享对象落在同一行导致互相污染
#define SHARED_MEMORY_DEFINE(type, name) \
    typedef struct \
    { \
        uint32 write_idx; \
        uint32 latest_idx; \
        uint32 read_idx; \
        type buffer[3]; \
    } shared_##name##_payload_t; \
    typedef union \
    { \
        shared_##name##_payload_t payload; \
        uint8 reserved[SHARED_MEM_ALIGN_UP(sizeof(shared_##name##_payload_t), SHARED_MEM_CACHE_LINE_SIZE)]; \
    } shared_##name##_storage_t; \
    _Pragma("location = \".system_shared_data\"") \
    _Pragma(SHARED_MEM_DATA_ALIGNMENT_PRAGMA) \
    volatile shared_##name##_storage_t s_shared_##name = {.payload = {0, 1, 2, {0}}}; \
    bool shared_##name##_read(type *out_value) \
    { \
        return shared_mem_read_triple_buffer(&s_shared_##name.payload.write_idx, \
                                             &s_shared_##name.payload.latest_idx, \
                                             &s_shared_##name.payload.read_idx, \
                                             (const volatile void *)&s_shared_##name.payload.buffer[0], \
                                             (const volatile void *)&s_shared_##name.payload.buffer[1], \
                                             (const volatile void *)&s_shared_##name.payload.buffer[2], \
                                             out_value, \
                                             (uint32)sizeof(type)); \
    } \
    void shared_##name##_write(const type *value) \
    { \
        shared_mem_write_triple_buffer(&s_shared_##name.payload.write_idx, \
                                       &s_shared_##name.payload.latest_idx, \
                                       &s_shared_##name.payload.read_idx, \
                                       (volatile void *)&s_shared_##name.payload.buffer[0], \
                                       (volatile void *)&s_shared_##name.payload.buffer[1], \
                                       (volatile void *)&s_shared_##name.payload.buffer[2], \
                                       value, \
                                       (uint32)sizeof(type)); \
    }

#endif
