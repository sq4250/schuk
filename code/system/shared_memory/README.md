# 共享内存说明

## 目标

这个模块只负责一件事：在双核之间传递**业务共享数据**。

当前统一采用 `latest-only` 语义：

1. 一个共享对象只有一个写端。
2. 读端只关心“当前最新的完整值”。
3. 中间旧值允许被直接覆盖。
4. 如果业务需要历史数据，由读端自己在本地缓存。
5. `printf/system_log` 不走这套接口，日志链路和业务共享内存分开。

这套语义适合姿态、估计量、状态量、传感器快照这类“只要最新值”的场景。

---

## 文件

当前目录只保留两个核心文件：

```text
shared_memory.h   对外接口、宏、使用入口
shared_memory.c   底层实现（cache 同步、一致性校验）
```

也就是说，这个模块现在只保留“机制”，不再额外维护一套共享对象列表。
具体共享对象应该定义在离业务最近的模块里。

---

## 核心接口

见 [shared_memory.h](/C:/Users/31903/Desktop/Polit/project/code/system/shared_memory/shared_memory.h)：

```c
bool shared_mem_read_latest_bytes(...);
void shared_mem_write_latest_bytes(...);

SHARED_MEMORY_DECLARE(type, name)
SHARED_MEMORY_DEFINE(type, name)
```

日常业务代码一般**不要直接调用** `shared_mem_read_latest_bytes()` / `shared_mem_write_latest_bytes()`。
上层应该优先使用：

```c
SHARED_MEMORY_DECLARE(type, name)
SHARED_MEMORY_DEFINE(type, name)
```

生成出来的接口形态固定为：

```c
bool shared_xxx_read(type *out_value, uint32 *seq_out);
void shared_xxx_write(const type *value);
```

说明：

1. `shared_xxx_write(...)`：发布一个新的最新快照。
2. `shared_xxx_read(...)`：读取当前最新的完整快照。
3. `seq_out` 可以传 `NULL`。
4. 如果写端还从未发布过数据，`shared_xxx_read(...)` 会返回 `false`。

---

## 推荐用法

### 场景一：共享对象只在一个 `.c` 文件里使用

这是最简单、也最推荐的方式。

直接在这个 `.c` 文件里：

1. 定义类型
2. 定义共享对象
3. 直接调用读写接口

示例：

```c
#include "shared_memory.h"

typedef struct
{
    float roll;
    float pitch;
    float yaw;
} shared_attitude_t;

SHARED_MEMORY_DEFINE(shared_attitude_t, attitude)
```

这样会自动生成两个函数：

```c
bool shared_attitude_read(shared_attitude_t *out_value, uint32 *seq_out);
void shared_attitude_write(const shared_attitude_t *value);
```

写端使用：

```c
shared_attitude_t att;

att.roll = roll;
att.pitch = pitch;
att.yaw = yaw;
shared_attitude_write(&att);
```

读端使用：

```c
shared_attitude_t att;

if (shared_attitude_read(&att, NULL))
{
    // 这里拿到的是当前最新完整值
}
```

---

### 场景二：共享对象要跨多个文件使用

这时候建议拆成：

1. 一个头文件：放类型定义和 `SHARED_MEMORY_DECLARE(...)`
2. 一个 `.c` 文件：放 `SHARED_MEMORY_DEFINE(...)`

例如：

头文件：

```c
// attitude_shared.h
#ifndef _ATTITUDE_SHARED_H_
#define _ATTITUDE_SHARED_H_

#include "shared_memory.h"

typedef struct
{
    float roll;
    float pitch;
    float yaw;
} shared_attitude_t;

SHARED_MEMORY_DECLARE(shared_attitude_t, attitude);

#endif
```

定义文件：

```c
// attitude_shared.c
#include "attitude_shared.h"

SHARED_MEMORY_DEFINE(shared_attitude_t, attitude)
```

之后其他文件只要：

```c
#include "attitude_shared.h"
```

就可以直接调用：

```c
shared_attitude_write(&att);
shared_attitude_read(&att, NULL);
```

---

## `seq_out` 有什么用

`shared_xxx_read(..., &seq)` 里的 `seq_out` 主要有两个用途：

1. 判断这次读到的是不是一次“新发布”的数据。
2. 统计自己中间跳过了多少次发布。

如果业务只需要“拿最新值然后用”，那就直接传 `NULL`：

```c
shared_attitude_read(&att, NULL);
```

只有在你真的要做“新数据检测”时，才需要关心 `seq_out`。

---

## 为什么这套是安全的

这套 latest-only 方案不是简单的裸全局变量，而是做了完整的一致性处理：

1. 共享对象被放到 `.system_shared_data` 段。
2. 每个共享对象独占一个 cache line，并按 cache line 对齐补齐，避免不同共享对象互相污染。
3. 写端发布顺序是：`seq 变奇数 -> 写 data -> seq 变偶数`。
4. 读端会在读数据前后都检查 `seq`，防止读到半包。
5. `shared_memory.c` 内部会显式做 `DCache clean/invalidate`，保证双核可见性。

所以即便：

1. 两个核心频率不一致
2. 写端比读端快很多
3. 读端会跳过很多中间值

读端拿到的仍然是“当前最新的完整值”，而不是撕裂数据。

---

## 适合什么场景

适合：

1. 姿态估计结果
2. TOF 距离快照
3. 速度/高度估计量
4. 控制状态量
5. 只关心最新值、不需要保序消费的数据

不适合：

1. 必须一条不漏消费的消息流
2. 必须严格按时间顺序处理的命令队列
3. 日志字节流

这些场景应该使用别的机制，不要强行套这套 latest-only 共享快照。

---

## 注意事项

1. `SHARED_MEMORY_DEFINE(type, name)` 只能出现一次，因为它会真正定义共享对象实体。
2. `SHARED_MEMORY_DECLARE(type, name)` 可以放在头文件里，供多个文件引用。
3. 不要向上层暴露裸共享存储符号，上层只调用 `shared_xxx_read/write()`。
4. 不要把日志链路混进业务共享内存。
5. 如果将来某个业务需要“历史”，请在读取端自己缓存，不要改坏这套 latest-only 语义。

---

## 当前建议

后续新加的双核业务共享数据，统一按下面这个模式写：

1. 定义业务类型
2. 用 `SHARED_MEMORY_DECLARE/DEFINE` 生成接口
3. 写端只负责 `shared_xxx_write(&data)`
4. 读端只负责 `shared_xxx_read(&data, NULL)` 或 `shared_xxx_read(&data, &seq)`

保持这个约定，代码会最简洁，也最不容易乱。
