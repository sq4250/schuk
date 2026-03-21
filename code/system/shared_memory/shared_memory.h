#ifndef _SHARED_MEMORY_H_
#define _SHARED_MEMORY_H_

#include <stdbool.h>

#include "zf_common_typedef.h"

#define SHARED_MEM_CACHE_LINE_SIZE_VALUE 32
#define SHARED_MEM_CACHE_LINE_SIZE ((uint32)SHARED_MEM_CACHE_LINE_SIZE_VALUE)

// latest-only 共享快照读取（单写者，读取端只关心最新完整值）
bool shared_mem_read_latest_bytes(const volatile uint32 *seq_addr,
                                  const volatile void *data_addr,
                                  void *dst,
                                  uint32 size,
                                  uint32 *seq_out);

// latest-only 共享快照写入（单写者，每次发布覆盖旧值）
void shared_mem_write_latest_bytes(volatile uint32 *seq_addr,
                                   volatile void *data_addr,
                                   const void *src,
                                   uint32 size);

#define SHARED_MEM_STRINGIFY_IMPL(x) #x
#define SHARED_MEM_STRINGIFY(x) SHARED_MEM_STRINGIFY_IMPL(x)
#define SHARED_MEM_DATA_ALIGNMENT_PRAGMA \
    SHARED_MEM_STRINGIFY(data_alignment=SHARED_MEM_CACHE_LINE_SIZE_VALUE)

#define SHARED_MEM_ALIGN_UP(size, align) \
    ((((uint32)(size)) + ((uint32)(align) - 1u)) & ~((uint32)(align) - 1u))

// 在模块头文件里声明 latest-only 共享对象接口。
#define SHARED_MEMORY_DECLARE(type, name) \
    bool shared_##name##_read(type *out_value, uint32 *seq_out); \
    void shared_##name##_write(const type *value)

// 在某个 .c 文件里定义 latest-only 共享对象实体与访问函数。
// 每个共享对象独占 cache line，避免不同共享对象落在同一行导致互相污染。
#define SHARED_MEMORY_DEFINE(type, name) \
    typedef struct \
    { \
        uint32 seq; \
        type data; \
    } shared_##name##_payload_t; \
    typedef union \
    { \
        shared_##name##_payload_t payload; \
        uint8 reserved[SHARED_MEM_ALIGN_UP(sizeof(shared_##name##_payload_t), SHARED_MEM_CACHE_LINE_SIZE)]; \
    } shared_##name##_storage_t; \
    _Pragma("location = \".system_shared_data\"") \
    _Pragma(SHARED_MEM_DATA_ALIGNMENT_PRAGMA) \
    volatile shared_##name##_storage_t s_shared_##name = {0}; \
    bool shared_##name##_read(type *out_value, uint32 *seq_out) \
    { \
        return shared_mem_read_latest_bytes(&s_shared_##name.payload.seq, \
                                            (const volatile void *)&s_shared_##name.payload.data, \
                                            out_value, \
                                            (uint32)sizeof(type), \
                                            seq_out); \
    } \
    void shared_##name##_write(const type *value) \
    { \
        shared_mem_write_latest_bytes(&s_shared_##name.payload.seq, \
                                      (volatile void *)&s_shared_##name.payload.data, \
                                      value, \
                                      (uint32)sizeof(type)); \
    }

#endif
