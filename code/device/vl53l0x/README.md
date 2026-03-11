# VL53L0X 测距驱动

`VL53L0X` 是一款基于 ToF 的单点激光测距传感器，通过 IIC 通信。  
当前驱动已经按本工程设备层风格封装为 **返回实例的对象式接口**，底层使用逐飞的 `soft_iic` 驱动。

该驱动适合当前工程中“单个 VL53L0X 设备”的使用场景。

---

## 特性

- 返回实例：`vl53l0x_init(...)` 直接返回 `vl53l0x_obj_t`
- 风格统一：全部使用小写蛇形命名
- 平台适配：底层使用逐飞 `soft_iic` 接口
- 支持连续测距模式
- 支持读取距离、信号率、环境光强
- 支持简单模式切换：默认 / 高精度 / 长距离 / 高速

---

## 文件说明

- `vl53l0x.h`：对外接口、对象结构体、模式定义
- `vl53l0x.c`：驱动实现、寄存器配置、初始化流程

---

## 数据结构

```c
typedef struct
{
    uint16 distance_mm;
    uint16 signal_rate;
    uint16 ambient_rate;
    uint8 range_status;
} vl53l0x_data_t;

typedef struct
{
    soft_iic_info_struct iic;
    gpio_pin_enum xshut_pin;
    uint8 address;
    uint8 status;
    uint8 mode;
    uint8 continuous_mode;
    uint8 stop_variable;
    uint16 last_distance_mm;
    uint8 last_range_status;
} vl53l0x_obj_t;
```

### 字段说明

- `status`：驱动初始化状态，`1` 表示初始化成功，`0` 表示失败
- `mode`：当前测距模式
- `continuous_mode`：是否处于连续测距状态
- `last_distance_mm`：最近一次读取到的距离值，单位 `mm`
- `last_range_status`：最近一次测距状态

---

## 模式定义

在 `vl53l0x.h` 中定义了以下模式：

```c
#define VL53L0X_MODE_DEFAULT          (0)
#define VL53L0X_MODE_HIGH_ACCURACY    (1)
#define VL53L0X_MODE_LONG_RANGE       (2)
#define VL53L0X_MODE_HIGH_SPEED       (3)
```

### 模式说明

- `VL53L0X_MODE_DEFAULT`
  - 默认模式
  - 平衡速度、稳定性和测距效果
- `VL53L0X_MODE_HIGH_ACCURACY`
  - 高精度模式
  - 更适合稳定环境下精度优先场景
- `VL53L0X_MODE_LONG_RANGE`
  - 长距离模式
  - 更适合目标反射较弱或距离较远场景
- `VL53L0X_MODE_HIGH_SPEED`
  - 高速模式
  - 更适合刷新率优先场景

---

## API 说明

```c
vl53l0x_obj_t vl53l0x_init(gpio_pin_enum scl_pin,
                           gpio_pin_enum sda_pin,
                           gpio_pin_enum xshut_pin,
                           uint8 address,
                           uint32 soft_iic_delay);

uint8 vl53l0x_start_continuous(vl53l0x_obj_t *obj);
uint8 vl53l0x_stop_continuous(vl53l0x_obj_t *obj);
uint8 vl53l0x_data_ready(vl53l0x_obj_t *obj);
uint8 vl53l0x_read(vl53l0x_obj_t *obj, uint16 *distance_mm, uint8 *range_status);
uint8 vl53l0x_read_full(vl53l0x_obj_t *obj, vl53l0x_data_t *data);
uint8 vl53l0x_set_mode(vl53l0x_obj_t *obj, uint8 mode);
```

### 返回值约定

除 `vl53l0x_init(...)` 外，其余接口均返回：

- `1`：操作成功
- `0`：操作失败，或当前没有新数据

---

## 初始化说明

### 1. IIC 引脚

初始化时需要传入：

- `scl_pin`：IIC 时钟引脚
- `sda_pin`：IIC 数据引脚
- `xshut_pin`：模块 `XSHUT` 引脚；如果没有接，传 `NC`
- `address`：设备地址，默认使用 `VL53L0X_DEFAULT_ADDRESS`
- `soft_iic_delay`：逐飞软件 IIC 延时，默认可使用 `VL53L0X_DEFAULT_IIC_DELAY`

### 2. 关于 `xshut_pin`

如果硬件连接了 `XSHUT`，驱动初始化时会自动执行一次硬件复位，这通常更稳。  
如果没有接该引脚，可以直接传 `NC`。

---

## 使用示例

### 最小使用示例

```c
#include "vl53l0x.h"

static vl53l0x_obj_t tof;

void app_init(void)
{
    tof = vl53l0x_init(P19_0,
                       P19_1,
                       NC,
                       VL53L0X_DEFAULT_ADDRESS,
                       VL53L0X_DEFAULT_IIC_DELAY);
}

void app_loop(void)
{
    uint16 distance_mm;
    uint8 range_status;

    if (tof.status && vl53l0x_data_ready(&tof))
    {
        if (vl53l0x_read(&tof, &distance_mm, &range_status))
        {
            if (range_status == VL53L0X_STATUS_VALID)
            {
                // 使用 distance_mm
            }
        }
    }
}
```

### 读取完整数据

```c
vl53l0x_data_t data;

if (tof.status && vl53l0x_read_full(&tof, &data))
{
    // data.distance_mm
    // data.signal_rate
    // data.ambient_rate
    // data.range_status
}
```

### 切换模式

```c
vl53l0x_set_mode(&tof, VL53L0X_MODE_LONG_RANGE);
```

---

## 典型调用流程

```text
系统初始化
    |
vl53l0x_init(...)
    |
检查 obj.status
    |
主循环中轮询 vl53l0x_data_ready(...)
    |
vl53l0x_read(...) / vl53l0x_read_full(...)
```

---

## 注意事项

### 1. 当前实现面向单个设备

当前驱动默认按“单个 VL53L0X 模块”场景设计。  
如果后续需要一条总线上挂多个 VL53L0X，建议再结合 `XSHUT` 做多设备地址分配流程。

### 2. 测距状态判断

建议在使用距离值前，先判断 `range_status`：

- `VL53L0X_STATUS_VALID`：数据有效
- 其它状态：可能表示信号弱、超范围、环境不佳等情况

### 3. 连续测距模式

当前初始化完成后会启动连续测距。  
如果有需要，也可以手动调用：

- `vl53l0x_stop_continuous(...)`
- `vl53l0x_start_continuous(...)`

### 4. 引脚与硬件连接

请确认：

- IIC 连接正确
- 电源稳定
- 模块有上拉或总线上已有上拉
- 如果接了 `XSHUT`，其引脚定义正确

---

## 调试建议

如果初始化失败或始终读不到数据，建议按以下顺序排查：

1. 检查 `tof.status` 是否为 `1`
2. 检查 `SCL / SDA` 引脚定义是否正确
3. 检查模块供电是否正常
4. 检查 `XSHUT` 是否接反、是否误配置
5. 检查软件 IIC 延时参数是否过小
6. 先使用默认模式测试，再切换到其它模式

---

## 设计说明

本驱动的实现风格参考了本工程现有设备驱动：

- 初始化返回对象实例
- 接口命名统一
- 设备状态保存在对象中
- 上层通过对象指针进行操作

这样更方便后续接入 `device_manager` 或直接在业务模块中独立使用。