# VL53L0X 驱动说明

## 概述

这个驱动把 `VL53L0X/DL1A` 适配到了工程里的 `device_manager`。

当前版本的设计思路比较简单：

- 只保留软件 I2C
- 初始化返回一个普通的 `vl53l0x_obj_t`
- 运行时统一通过 `device_handle_t *` 访问
- 接口采用“更新”和“读取”分离的模式

推荐使用方式：

- 固定一个上下文负责 `vl53l0x_update()`
- 其他地方只调用 `vl53l0x_read()`

不要在多个中断里同时调用 `vl53l0x_update()`。

## 对外接口

头文件位置：

`project/code/device/vl53l0x/vl53l0x.h`

```c
vl53l0x_obj_t vl53l0x_init(gpio_pin_enum scl_pin,
                           gpio_pin_enum sda_pin,
                           gpio_pin_enum xshut_pin);

void vl53l0x_update(device_handle_t *handle);
uint16 vl53l0x_read(device_handle_t *handle, uint8 *range_status);
void vl53l0x_int_handler(void);
```

## 对象结构

当前 `vl53l0x_obj_t` 只保留了基础引脚配置和缓存数据：

```c
typedef struct
{
    gpio_pin_enum scl_pin;
    gpio_pin_enum sda_pin;
    gpio_pin_enum xshut_pin;

    volatile uint16 dis;
    volatile uint8 status;
} vl53l0x_obj_t;
```

字段含义：

- `scl_pin`、`sda_pin`、`xshut_pin`：初始化时使用的引脚
- `dis`：最近一次缓存的距离值，单位 mm
- `status`：最近一次缓存状态

状态定义：

- `VL53L0X_STATUS_VALID`：当前缓存距离有效
- `VL53L0X_STATUS_NOT_READY`：当前还没有新的有效值
- `VL53L0X_STATUS_HW_ERROR`：设备初始化失败，或者句柄无效

## 使用方法

### 1. 初始化

一般在 `system_device_init()` 中初始化，然后交给 `device_manager` 注册。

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

`vl53l0x_update()` 会真正访问传感器，通过软件 I2C 读取数据，并刷新对象里的缓存值。

```c
vl53l0x_update(vl53l0x_dev);
```

这个接口不返回值。更新结果会直接写入对象缓存，后续通过 `vl53l0x_read()` 读取。

推荐：

- 放在一个固定的周期中断里调用
- 不要在多个中断里同时调用

### 3. 读取

`vl53l0x_read()` 只读取缓存，不访问总线。

```c
uint8 status;
uint16 dis = vl53l0x_read(vl53l0x_dev, &status);
```

是否可用由 `status` 决定。

## 推荐的中断模型

推荐分工：

- 更新中断：只调用 `vl53l0x_update()`
- 读取/打印/控制逻辑：只调用 `vl53l0x_read()`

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

这和当前测试代码是一致的：

- `project/user_cyt4bb7/cm7_0_isr.c`
- `project/code/system/initial/init.c`

## 说明

- `vl53l0x_read()` 是纯缓存读取。如果没有调用 `vl53l0x_update()`，数据不会变化。
- 上层判断数据是否可用时，直接看 `status` 就够了。
- 如果以后需要支持“多个消费者判断是否来了新样本”，更建议增加样本计数器，而不是再加一个单 bit 标志位。
