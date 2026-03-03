# RTE (Run-Time Environment) 数据总线模块

RTE 模块是本项目专门为了实现**数据彻底解耦**、**多核/中断并发的数据同步安全**以及**无感通讯**而设计的核心微型总线系统。如果你需要在不同模块之间（例如：串口与底盘、菜单与云台、传感器与滤波器）传递数据，请务必使用本模块，告别混乱的全局变量和复杂的外部函数直接调用！

---

## 为什么要使用 RTE？

在传统的嵌入式代码中，如果串口收到了目标速度指令要传给底盘，往往会存在两种糟糕的设计：
1. **强耦合**: 串口解析文件里直接 `#include "chassis.h"`，然后调用 `Chassis_SetSpeed(...)`。这导致了模块间的网状依赖，日后若替换底盘模块，串口模块会跟着报错。
2. **全局变量满天飞**: 定义一个 `extern float g_target_vx;`。这会导致：谁都可以改这个变量，而且底盘在定时器中断里**不知道这个变量是谁在什么时候改的，也不知道它是不是刚刚收到的新数据**。在多任务、多中断或多核（如 TC264）环境下，直接读写浮点全局变量甚至会导致数据截断（读写撕裂，导致飞车）。

**RTE 模式完美解决了这些痛点。** 
它通过极轻量的宏定义实现了一个“发布-订阅（Pub/Sub）”机制。

---

## 核心原理与优势

RTE 使用宏 `RTE_DECLARE_SIGNAL`，在**零运行时开销**（所有函数均通过 `static inline` 内联处理）的前提下，自动为每一种“数据流（Topic/Signal）”生成专属的数据类型、内部变量、**脏数据标记（Updated Flag）**以及类型安全的读写函数。

- **生产者（Write）**：只负责将数据塞进总线对应的槽位，不关心谁会去处理（如 UI 层、串口层）。
- **消费者（Read）**：在自己觉得合适的时间去总线上“拉取”数据，不关心数据是从哪来的（如 算法层、控制层）。
- **更新检测**：消费者在 `read` 时，函数会返回 `bool`，明确告知这笔数据**是不是刚被写入的新数据**，避免重复处理。

---

## 快速上手教程

### 1. 新建一种数据通讯 (操作 `rte.h` 和 `rte.c`)

如果你想在系统里增加一个“**云台目标角度**”的数据流：

**第一步**：在 `rte.h` 中定义数据的结构体。
```c
// rte.h
typedef struct {
    float pitch;
    float yaw;
} rte_gimbal_target_t;
```

**第二步**：在 `rte.h` 里使用宏声明信号及其衍生函数。
```c
// rte.h
// 格式：RTE_DECLARE_SIGNAL(结构体类型, 信号名)
RTE_DECLARE_SIGNAL(rte_gimbal_target_t, gimbal_target)
```

**第三步**：在 `rte.c` 里实例化全局内存。
```c
// rte.c
// 格式必须与 rte.h 里的声明完全一致
RTE_DEFINE_SIGNAL(rte_gimbal_target_t, gimbal_target)
```

搞定！这个时候，系统里已经自动为你生成了以下两个极其好用的函数：
- `void rte_write_gimbal_target(const rte_gimbal_target_t *data);` 
- `bool rte_read_gimbal_target(rte_gimbal_target_t *out_data);`

### 2. 作为发送方（如：串口接收任务、菜单按键等）写入数据

发送方通常位于后台业务任务中。它完全不需要知道云台模块的底层怎么运作，只要往对应的总线通道写数据即可：

```c
#include "rte.h"

// 假设这里是串口解析完成的回调函数
void on_uart_received(float p_val, float y_val) {
    rte_gimbal_target_t target = {
        .pitch = p_val,
        .yaw = y_val
    };

    // 把解析好的数据发往总线，RTE内部会自动置位“已更新”标志，完事！
    rte_write_gimbal_target(&target);
}
```

### 3. 作为接收方（如：前后台桥接任务、控制任务）读取数据

**最佳实践：前后台分离架构（Foreground / Background）**
如果底层算法（如底盘 PID、姿态计算）运行在极高频的硬实时中断（如 `1ms` 的 `polit_control_loop`）中，我们**强烈建议**不要在 1ms 中断里直接调用 `rte_read`（虽说开销很小，但在架构上污染了硬实时计算）。

**推荐的做法是**：借助于后台独立大任务（如 `app_rte_bridge.c`）来“搬运”数据。

```c
#include "rte.h"
#include "gimbal.h" // 假设有一个云台控制库

// 这个函数放在 main.c 的 while(1) 后台死循环中执行
void app_rte_bridge_task(void) {
    rte_gimbal_target_t target;

    // rte_read_xxx 函数会返回一个 bool 值。
    // 如果返回 true，说明有人（串口/菜单）刚才写入了**新的**数据！
    // 如果返回 false，说明数据没变化，无需重复下发。
    if (rte_read_gimbal_target(&target)) {
        
        // 数据确实被更新了，调用底层的 Setter 通信接口修改参数
        gimbal_set_target(target.pitch, target.yaw);
    }
}
```

而在你真正的硬实时底层（如 `gimbal.c`）：
```c
// gimbal.c 不包含任何 rte.h 的信息，做到彻底解耦！

static float s_target_pitch;
static float s_target_yaw;

// 提供外部修改的 Setter (给后台循环调用)
void gimbal_set_target(float pitch, float yaw) {
    s_target_pitch = pitch;
    s_target_yaw = yaw;
}

// 1ms 中断
void gimbal_control_loop(void) {
    // 纯血数学计算，没有任何系统调度的污染
    float err = s_target_pitch - get_current_pitch();
    // pid_compute(...)
}
```

---

## TC264 多核与多中断使用注意事项（并发安全）

如果出现以下情况：
1. **多核通信**：发送方在 CPU0 运行，接收方在 CPU1 运行。
2. **高低频互斥**：发送方在很低频率的大循环中，接收方在 1ms 的中断中直接读取。

因为 TC264 架构或浮点数机制，可能无法保证一个 12 Bytes 或更长的浮点结构体能在一瞬间原子性写入完成。为了防止“写了一半被中途读走”的严重“读写撕裂”问题（导致读取杂乱异常的数据引起飞车）：

**请务必打开 `rte.h` 里宏定义中的关中断或自旋锁保护注释！**

```c
// rte.h 内部宏实现参考：
static inline void rte_write_##name(const type *data) { \
    uint32_t ctx = IfxCpu_DisableInterrupts();  // <-- 解开这行保护写入原子性 \
    _rte_##name##_data = *data; \
    _rte_##name##_updated = true; \
    IfxCpu_RestoreInterrupts(ctx);              // <-- 解开这行 \
}
```
对于不需要多核或纯属相同优先级的中断之间通讯，可以保持注释状态以提升纳秒级的性能。
