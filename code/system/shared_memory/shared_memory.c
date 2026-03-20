#include "shared_memory.h"
#include "zf_common_headfile.h"

// ======================== 缓存同步操作 ========================
static inline void cache_clean_addr(volatile void *addr, uint32 size)
{
    // 清空指定地址的DCache（写入到内存）
    SCB_CleanDCache_by_Addr((uint32_t *)addr, (int32_t)size);
}

static inline void cache_invalidate_addr(volatile void *addr, uint32 size)
{
    // 使指定地址的DCache无效（从内存重新读取）
    SCB_InvalidateDCache_by_Addr((uint32_t *)addr, (int32_t)size);
}

// ======================== 内存屏障 ========================
static inline void memory_barrier(void)
{
    __DMB();
}

// ======================== 共享内存访问接口 ========================
void shared_mem_write_u32(volatile uint32 *addr, uint32 value)
{
    if (NULL == addr)
    {
        return;
    }

    *addr = value;
    memory_barrier();
    cache_clean_addr(addr, sizeof(uint32));
}

uint32 shared_mem_read_u32(volatile uint32 *addr)
{
    uint32 value;

    if (NULL == addr)
    {
        return 0u;
    }

    cache_invalidate_addr(addr, sizeof(uint32));
    memory_barrier();
    value = *addr;
    return value;
}

void shared_mem_write_u8(volatile uint8 *addr, uint8 value)
{
    if (NULL == addr)
    {
        return;
    }

    *addr = value;
    memory_barrier();
    cache_clean_addr(addr, sizeof(uint8));
}

uint8 shared_mem_read_u8(volatile uint8 *addr)
{
    uint8 value;

    if (NULL == addr)
    {
        return 0u;
    }

    cache_invalidate_addr(addr, sizeof(uint8));
    memory_barrier();
    value = *addr;
    return value;
}
