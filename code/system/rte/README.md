# RTE (Run-Time Environment) 数据总线模块

`RTE` 是本项目在模块间、ISR 间、双核间传递结构化数据的统一总线。

当前这版重点服务于 `CYT4BB7` 双核通信：

- `CM7_1` 发布姿态、TOF、Z 轴速度等感知数据
- `CM7_0` 读取快照并执行控制

---

## 当前实现特点

### 1. 使用快照而不是“更新标志消费”

当前 `RTE_DECLARE_SIGNAL` 生成的信号结构为：

```c
typedef struct {
    volatile uint32_t sequence;
    volatile bool valid;
    volatile type data;
} rte_xxx_signal_t;
```

写入时流程：

1. `sequence++`
2. 写入整份 `data`
3. `valid = true`
4. `sequence++`

读取时流程：

1. 检查 `valid`
2. 读取 `sequence`
3. 拷贝 `data`
4. 再读一次 `sequence`
5. 如果前后不一致或处于奇数写入中，则重试

这样可以保证读取到的是一份一致快照，避免旧版 `updated flag` 在多个 getter 连续读取时丢数据。

### 2. RTE 信号放在共享 RAM

`rte.c` 中的全局信号通过：

```c
#pragma location = ".global_ram_data"
```

放入链接脚本预留的共享 RAM 段，供 `CM7_0 / CM7_1` 同时访问。

### 3. 配合关闭 DCache 使用

在 `CYT4BB7` 双核场景下，共享 RAM 若不处理缓存一致性，另一核可能一直读到旧值。

当前工程按官方 IPC 例程做法，在两核 `main` 启动时都调用了：

```c
SCB_DisableDCache();
```

---

## 当前信号

定义位于 `rte.h`：

- `imu_raw`
- `attitude`
- `z_velocity`
- `tof`

其中当前双核主链路主要使用：

- `attitude`：姿态解算结果，`CM7_1 -> CM7_0`
- `z_velocity`：Z 轴速度滤波结果，`CM7_1 -> CM7_0`
- `tof`：TOF 缓存数据，`CM7_1 -> CM7_0`

`timestamp_ms` 字段目前仅作为调试/诊断辅助字段，不参与一致性判断。

---

## 使用方法

### 1. 声明一种信号

在 `rte.h` 中定义数据类型：

```c
typedef struct {
    float pitch;
    float yaw;
} rte_gimbal_target_t;
```

声明信号：

```c
RTE_DECLARE_SIGNAL(rte_gimbal_target_t, gimbal_target)
```

在 `rte.c` 中定义存储：

```c
RTE_DEFINE_SIGNAL(rte_gimbal_target_t, gimbal_target)
```

### 2. 写入数据

```c
rte_gimbal_target_t target = {
    .pitch = 3.0f,
    .yaw = -2.0f,
};

rte_write_gimbal_target(&target);
```

### 3. 读取数据

```c
rte_gimbal_target_t target;

if (rte_read_gimbal_target(&target)) {
    gimbal_set_target(target.pitch, target.yaw);
}
```

---

## 在本项目中的推荐用法

### 推荐

- 外设核写 `RTE`
- 控制核读 `RTE`
- 算法模块对外暴露更高层 getter，例如：
  - `attitude_get_sample()`
  - `z_velocity_filter_read()`
  - `height` 内部读取 `tof`

### 不推荐

- 业务代码直接跨核共享裸全局变量
- 在多个 getter 之间依赖“读一次就清空”的旧语义
- 控制核直接访问 1 核设备对象

---

## 注意事项

1. `rte_read_xxx()` 返回 `false` 说明当前还没有有效数据，调用方需要准备默认行为。
2. `RTE` 只负责传输快照，不负责超时判断。若需要链路健康检查，请在上层根据时间戳或序号自行扩展。
3. 若后续恢复 DCache，则必须重新引入显式 cache maintenance 或其他一致性方案，不能直接沿用当前配置。

