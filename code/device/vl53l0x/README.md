# VL53L0X 驱动说明

## 概述

这个驱动把 `VL53L0X/DL1A` 适配到了工程里的 `device_manager`。

当前版本的设计思路是：

- 使用软件 I2C
- 初始化返回一个普通的 `vl53l0x_obj_t`
- 运行时统一通过 `device_handle_t *` 访问
- 接口采用“更新”和“读取”分离的模式

推荐使用方式：

- 固定一个上下文负责 `vl53l0x_update()`
- 其他地方只调用 `vl53l0x_read()`

不要在多个中断或多个上下文里同时调用 `vl53l0x_update()`。

## 对外接口

头文件位置：

- [vl53l0x.h](code/device/vl53l0x/vl53l0x.h)

```c
vl53l0x_obj_t vl53l0x_init(gpio_pin_enum scl_pin,
                           gpio_pin_enum sda_pin,
                           gpio_pin_enum xshut_pin);

void vl53l0x_update(device_handle_t *handle);
uint16 vl53l0x_read(device_handle_t *handle, uint8 *updated);
void vl53l0x_int_handler(void);
```

## 对象结构

当前 `vl53l0x_obj_t` 保留引脚配置与最近一次缓存结果：

```c
typedef struct
{
    gpio_pin_enum scl_pin;
    gpio_pin_enum sda_pin;
    gpio_pin_enum xshut_pin;

    volatile uint16 dis;
    volatile uint8 status;
    volatile uint8 updated;
} vl53l0x_obj_t;
```

字段含义：

- `scl_pin`、`sda_pin`、`xshut_pin`：初始化时使用的引脚
- `dis`：最近一次缓存的距离值，单位 mm
- `status`：最近一次缓存状态
- `updated`：是否有新的测距结果被刷新到缓存

状态定义：

- `VL53L0X_STATUS_VALID`：当前缓存距离有效
- `VL53L0X_STATUS_NOT_READY`：当前还没有新的有效值
- `VL53L0X_STATUS_HW_ERROR`：设备初始化失败，或者句柄无效

## 当前接口语义

### 1. 初始化

一般在设备初始化阶段创建对象，再视项目需要交给 `device_manager` 注册。

示例：

```c
manager.vl53l0x = vl53l0x_init(P19_0, P19_1, P19_2);
device_init(&manager);
```

注册后，通过下面的方式获取设备句柄：

```c
device_handle_t *vl53l0x_dev = device_get(DEVICE_VL53L0X);
```

### 2. 更新

`vl53l0x_update()` 会真正访问传感器，通过软件 I2C 触发测距并刷新对象缓存。

```c
vl53l0x_update(vl53l0x_dev);
```

这个接口不返回距离值，更新结果会写入对象内部缓存。

推荐：

- 放在固定周期任务中调用
- 不要在多个中断或多个任务里并发调用

### 3. 读取

`vl53l0x_read()` 读取的是最近一次缓存结果，不负责完整刷新总线数据。

```c
uint8 updated = 0;
uint16 dis = vl53l0x_read(vl53l0x_dev, &updated);
```

其中：

- 返回值 `dis` 是当前缓存距离
- 第二参数 `updated` 表示这次读取前是否有新的缓存结果

如果不关心这个标志，可以传 `NULL`。

## 推荐的调用模型

推荐分工：

- 更新侧：周期性调用 `vl53l0x_update()`
- 业务侧：通过 `vl53l0x_read()` 读取缓存结果

示例：

```c
void pit0_ch2_isr(void)
{
    pit_isr_flag_clear(PIT_CH2);
    device_handle_t *vl53l0x_dev = device_get(DEVICE_VL53L0X);
    vl53l0x_update(vl53l0x_dev);
}

void pit0_ch1_isr(void)
{
    pit_isr_flag_clear(PIT_CH1);
    device_handle_t *vl53l0x_dev = device_get(DEVICE_VL53L0X);
    uint16 dis = vl53l0x_read(vl53l0x_dev, NULL);
    printf("%d mm\r\n", dis);
}
```

这表示一种推荐接入方式，不代表当前仓库主线已经这样启用。

## 当前项目中的接入状态

- `DEVICE_VL53L0X` 已经在 `device_manager` 的设备 ID 中定义
- `device_manager_t` 中也预留了 `vl53l0x_obj_t` 槽位
- 但当前主线初始化代码 `init_cm7_0.c` / `init_cm7_1.c` 并没有实际启用 VL53L0X

所以这份文档描述的是当前驱动能力与推荐接入方式，而不是当前主线运行时一定已经接上该传感器。

## 说明

- `vl53l0x_read()` 读取的是缓存值；如果上层长期不调用 `vl53l0x_update()`，距离值不会刷新。
- `updated` 适合给上层做“是否来了新样本”的判断。
- 如果后续需要支持多个消费者独立判断新数据，单个 `updated` 标志可能不够，更适合改成样本计数或序号模型。
