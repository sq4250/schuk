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

// ======================== 内部拷贝 ========================
static void shared_mem_write_bytes_internal(volatile void *addr, const void *src, uint32 size)
{
    const uint8 *src_bytes;
    volatile uint8 *dst_bytes;
    uint32 index;

    if ((addr == NULL) || (src == NULL) || (size == 0u))
    {
        return;
    }

    src_bytes = (const uint8 *)src;
    dst_bytes = (volatile uint8 *)addr;

    for (index = 0u; index < size; ++index)
    {
        dst_bytes[index] = src_bytes[index];
    }

    shared_mem_barrier();
    shared_mem_clean_addr(addr, size);
}

static void shared_mem_read_bytes_internal(const volatile void *addr, void *dst, uint32 size)
{
    const volatile uint8 *src_bytes;
    uint8 *dst_bytes;
    uint32 index;

    if ((addr == NULL) || (dst == NULL) || (size == 0u))
    {
        return;
    }

    shared_mem_invalidate_addr((volatile void *)addr, size);
    shared_mem_barrier();

    src_bytes = (const volatile uint8 *)addr;
    dst_bytes = (uint8 *)dst;

    for (index = 0u; index < size; ++index)
    {
        dst_bytes[index] = src_bytes[index];
    }
}

// ======================== latest-only 共享快照 ========================
bool shared_mem_read_latest_bytes(const volatile uint32 *seq_addr,
                                  const volatile void *data_addr,
                                  void *dst,
                                  uint32 size,
                                  uint32 *seq_out)
{
    uint32 seq_begin;
    uint32 seq_end;

    if ((seq_addr == NULL) || (data_addr == NULL) || (dst == NULL) || (size == 0u))
    {
        return false;
    }

    do
    {
        shared_mem_invalidate_addr((volatile void *)seq_addr, (uint32)sizeof(uint32));
        shared_mem_barrier();

        seq_begin = *seq_addr;
        if (0u == seq_begin)
        {
            return false;
        }
        if (seq_begin & 1u)
        {
            continue;
        }

        shared_mem_read_bytes_internal(data_addr, dst, size);
        shared_mem_barrier();

        shared_mem_invalidate_addr((volatile void *)seq_addr, (uint32)sizeof(uint32));
        shared_mem_barrier();
        seq_end = *seq_addr;
    } while ((seq_begin != seq_end) || (seq_end & 1u));

    if (seq_out != NULL)
    {
        *seq_out = seq_end;
    }

    return true;
}

void shared_mem_write_latest_bytes(volatile uint32 *seq_addr,
                                   volatile void *data_addr,
                                   const void *src,
                                   uint32 size)
{
    uint32 current_seq;
    uint32 next_seq;

    if ((seq_addr == NULL) || (data_addr == NULL) || (src == NULL) || (size == 0u))
    {
        return;
    }

    current_seq = *seq_addr;
    next_seq = (current_seq & ~1u) + 1u;

    *seq_addr = next_seq;
    shared_mem_barrier();
    shared_mem_clean_addr((volatile void *)seq_addr, (uint32)sizeof(uint32));

    shared_mem_write_bytes_internal(data_addr, src, size);

    next_seq++;
    *seq_addr = next_seq;
    shared_mem_barrier();
    shared_mem_clean_addr((volatile void *)seq_addr, (uint32)sizeof(uint32));
}
