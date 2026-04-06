# 共享内存说明

这个模块用于双核之间传递**结构体快照**。当前设计目标是：

- 读端尽可能获取一份**完整且最新的数据**
- 在生产者与消费者频率不一致时避免读到半包
- 允许跳过中间帧，但不要求保留全部历史数据

当前实现选择**三缓冲**而不是双缓冲，核心原因在于：三缓冲能够将“正在写入的数据”“当前最新可读的数据”“读端上一次消费的数据”明确分离，从而降低读写互相阻塞或覆盖的可能性，使状态切换更稳定、语义更清晰。

因此，这套实现更适合**单写端、单读端、只关心最新完整快照**的场景；如果业务要求“每一帧都必须处理”，那么当前三缓冲方案并不合适。

当前实现依赖以下三个基础机制：

1. 三缓冲切换
2. cache clean / invalidate
3. `__DMB()` 内存屏障

写端遵循“先写数据，再发布索引”的顺序；读端遵循“先确认最新索引，再读取对应 buffer”的顺序。因此，读端不会直接访问写端尚未完成写入的 buffer。

---

## 使用样例

底层接口如下：

```c
bool shared_mem_read_triple_buffer(...);
void shared_mem_write_triple_buffer(...);
```

上层通常不直接操作底层接口，而是通过宏生成共享对象：

```c
SHARED_MEMORY_DECLARE(type, name)
SHARED_MEMORY_DEFINE(type, name)
```

生成后的接口形态为：

```c
bool shared_xxx_read(type *out_value);
void shared_xxx_write(const type *value);
```

下面是一个最小使用示例：

```c
typedef struct {
    bool valid;
    int16_t x;
    int16_t y;
} target_point_t;

SHARED_MEMORY_DECLARE(target_point_t, target_point);
SHARED_MEMORY_DEFINE(target_point_t, target_point);
```

写端：

```c
shared_target_point_write(&target_point);
```

读端：

```c
target_point_t point;
if (shared_target_point_read(&point))
{
    // 拿到一份新的完整目标点
}
```

---

## 实现原理

每个共享对象内部都维护三块 buffer 和三个索引：

```c
typedef struct
{
    uint32 write_idx;
    uint32 latest_idx;
    uint32 read_idx;
    type buffer[3];
} shared_xxx_payload_t;
```

各字段含义如下：

- `write_idx`：写端下一次写入的目标 buffer
- `latest_idx`：当前最新且完整可读的数据所在 buffer
- `read_idx`：读端上一次成功消费的数据所在 buffer

写入流程可以概括为：

```text
1. 写端将数据写入 write_idx 指向的 buffer
2. 执行 cache clean
3. 将该 buffer 发布为新的 latest_idx
4. 将旧的 latest_idx 回收为新的 write_idx
```

读取流程可以概括为：

```text
1. 比较 latest_idx 与 read_idx 是否相同
2. 若不同，则说明存在新的完整数据
3. 读端切换到 latest_idx 指向的 buffer
4. 执行 invalidate cache 后拷出完整数据
5. 返回 true
```

因此，读端获取的是“当前最新的一份完整数据”，而不是一个逐帧保序的消息队列。

---