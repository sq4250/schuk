#include "shared_memory.h"

#include "zf_common_headfile.h"

#include <stdint.h>

// ======================== 缓存同步 ========================
static void shared_mem_clean_addr(volatile void *addr, uint32 size)
{
    uintptr_t start_addr;
    uintptr_t end_addr;

    if ((addr == NULL) || (size == 0u))
    {
        return;
    }

    start_addr = ((uintptr_t)addr) & ~((uintptr_t)SHARED_MEM_CACHE_LINE_SIZE - 1u);
    end_addr = (((uintptr_t)addr) + (uintptr_t)size + SHARED_MEM_CACHE_LINE_SIZE - 1u)
             & ~((uintptr_t)SHARED_MEM_CACHE_LINE_SIZE - 1u);

    SCB_CleanDCache_by_Addr((uint32_t *)start_addr, (int32_t)(end_addr - start_addr));
}

static void shared_mem_invalidate_addr(volatile void *addr, uint32 size)
{
    uintptr_t start_addr;
    uintptr_t end_addr;

    if ((addr == NULL) || (size == 0u))
    {
        return;
    }

    start_addr = ((uintptr_t)addr) & ~((uintptr_t)SHARED_MEM_CACHE_LINE_SIZE - 1u);
    end_addr = (((uintptr_t)addr) + (uintptr_t)size + SHARED_MEM_CACHE_LINE_SIZE - 1u)
             & ~((uintptr_t)SHARED_MEM_CACHE_LINE_SIZE - 1u);

    SCB_InvalidateDCache_by_Addr((uint32_t *)start_addr, (int32_t)(end_addr - start_addr));
}

static inline void shared_mem_barrier(void)
{
    __DMB();
}

// ======================== 三缓冲写入（生产者）========================
void shared_mem_write_triple_buffer(volatile uint32 *write_idx_addr,
                                    volatile uint32 *latest_idx_addr,
                                    volatile uint32 *read_idx_addr,
                                    volatile void *buffer0_addr,
                                    volatile void *buffer1_addr,
                                    volatile void *buffer2_addr,
                                    const void *src,
                                    uint32 size)
{
    const uint8 *src_bytes;
    volatile uint8 *dst_bytes;
    uint32 index;
    uint32 write_idx;
    uint32 old_latest;

    if ((write_idx_addr == NULL) || (latest_idx_addr == NULL) || (read_idx_addr == NULL)
        || (buffer0_addr == NULL) || (buffer1_addr == NULL) || (buffer2_addr == NULL)
        || (src == NULL) || (size == 0u))
    {
        return;
    }

    // 读取当前写入索引
    write_idx = *write_idx_addr;

    // 选择目标buffer
    if (write_idx == 0u)
    {
        dst_bytes = (volatile uint8 *)buffer0_addr;
    }
    else if (write_idx == 1u)
    {
        dst_bytes = (volatile uint8 *)buffer1_addr;
    }
    else
    {
        dst_bytes = (volatile uint8 *)buffer2_addr;
    }

    src_bytes = (const uint8 *)src;

    // 写入数据
    for (index = 0u; index < size; ++index)
    {
        dst_bytes[index] = src_bytes[index];
    }

    shared_mem_barrier();
    shared_mem_clean_addr((volatile void *)dst_bytes, size);

    // 交换：把写完的buffer变成latest，把旧的latest变成新的write
    old_latest = *latest_idx_addr;

    *latest_idx_addr = write_idx;  // 发布新数据
    shared_mem_barrier();
    shared_mem_clean_addr((volatile void *)latest_idx_addr, (uint32)sizeof(uint32));

    *write_idx_addr = old_latest;  // 下次写入用旧的latest buffer
    shared_mem_barrier();
    shared_mem_clean_addr((volatile void *)write_idx_addr, (uint32)sizeof(uint32));
}

// ======================== 三缓冲读取（消费者）========================
bool shared_mem_read_triple_buffer(volatile uint32 *write_idx_addr,
                                   volatile uint32 *latest_idx_addr,
                                   volatile uint32 *read_idx_addr,
                                   const volatile void *buffer0_addr,
                                   const volatile void *buffer1_addr,
                                   const volatile void *buffer2_addr,
                                   void *dst,
                                   uint32 size)
{
    const volatile uint8 *src_bytes;
    uint8 *dst_bytes;
    uint32 index;
    uint32 latest_idx;
    uint32 read_idx;
    uint32 old_read;

    if ((write_idx_addr == NULL) || (latest_idx_addr == NULL) || (read_idx_addr == NULL)
        || (buffer0_addr == NULL) || (buffer1_addr == NULL) || (buffer2_addr == NULL)
        || (dst == NULL) || (size == 0u))
    {
        return false;
    }

    // 读取latest索引
    shared_mem_invalidate_addr((volatile void *)latest_idx_addr, (uint32)sizeof(uint32));
    shared_mem_barrier();
    latest_idx = *latest_idx_addr;

    // 读取当前read索引
    read_idx = *read_idx_addr;

    // 判断是否有新数据
    if (latest_idx == read_idx)
    {
        return false;  // 没有新数据
    }

    // 交换：把latest变成read，把旧的read变成新的latest（给生产者用）
    old_read = read_idx;
    *read_idx_addr = latest_idx;
    *latest_idx_addr = old_read;

    // 选择源buffer
    if (latest_idx == 0u)
    {
        src_bytes = (const volatile uint8 *)buffer0_addr;
    }
    else if (latest_idx == 1u)
    {
        src_bytes = (const volatile uint8 *)buffer1_addr;
    }
    else
    {
        src_bytes = (const volatile uint8 *)buffer2_addr;
    }

    // 读取数据
    shared_mem_invalidate_addr((volatile void *)src_bytes, size);
    shared_mem_barrier();

    dst_bytes = (uint8 *)dst;

    for (index = 0u; index < size; ++index)
    {
        dst_bytes[index] = src_bytes[index];
    }

    return true;  // 读到新数据
}
