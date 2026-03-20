# 共享内存使用指南

## 文件结构

```
shared_memory/
├── shared_vars.c       定义所有共享变量
├── shared_vars.h       声明所有共享变量
├── shared_var.h        宏定义
├── shared_memory.c     底层实现
└── shared_memory.h     底层API
```

## 快速开始

### 1. 添加新的共享变量

**在 shared_vars.c 中定义：**
```c
SHARED_VAR(uint32, g_my_var, 0u);
```

**在 shared_vars.h 中声明：**
```c
SHARED_VAR_EXTERN(uint32, g_my_var);
```

### 2. 使用共享变量

```c
#include "shared_vars.h"

// 写入
shared_write_u32(g_my_var, 100);

// 读取
uint32 val = shared_read_u32(g_my_var);
```

## API说明

### 定义宏

```c
// 定义共享变量（在shared_vars.h中使用）
SHARED_VAR(type, name, init_val)

// 示例
SHARED_VAR(uint32, g_counter, 0u);
SHARED_VAR(uint8, g_flag, 0xFF);
```

### 访问宏

```c
// 32位读写
shared_write_u32(var, value)
shared_read_u32(var)

// 8位读写
shared_write_u8(var, value)
shared_read_u8(var)
```

## 完整示例

### shared_vars.c (定义)
```c
#include "shared_var.h"

SHARED_VAR(uint32, g_msg_ready, 0u);
SHARED_VAR(uint32, g_msg_data, 0u);
```

### shared_vars.h (声明)
```c
SHARED_VAR_EXTERN(uint32, g_msg_ready);
SHARED_VAR_EXTERN(uint32, g_msg_data);
```

### CM7_0 发送消息
```c
#include "shared_vars.h"

void send_message(uint32 data)
{
    shared_write_u32(g_msg_data, data);
    shared_write_u32(g_msg_ready, 1);
}
```

### CM7_1 接收消息
```c
#include "shared_vars.h"

uint32 receive_message(void)
{
    while (!shared_read_u32(g_msg_ready))
    {
        system_delay_ms(1);
    }

    uint32 data = shared_read_u32(g_msg_data);
    shared_write_u32(g_msg_ready, 0);
    return data;
}
```

## 工作原理

1. **共享内存段**：变量放在 `.system_shared_data` 段
2. **缓存同步**：
   - 写入时：清空DCache，确保写入内存
   - 读取时：使DCache无效，从内存读取
3. **内存屏障**：防止编译器和CPU重排序

## 链接脚本配置

确保链接脚本中配置了共享内存段：

```
place in ICFEDIT_region_RAM {section .system_shared_data};
```

## 注意事项

1. ✅ 共享变量在 `shared_vars.c` 定义一次
2. ✅ 在 `shared_vars.h` 声明供其他文件使用
3. ✅ 使用 `shared_read/write` 宏访问
4. ❌ 不要直接访问共享变量（会跳过缓存同步）
5. ❌ 不要在中断中频繁访问（有性能开销）

## 性能

- 读写延迟：~20个时钟周期
- 适用场景：低频率的核间通信
- 不适用：高频率数据传输（建议用DMA）
