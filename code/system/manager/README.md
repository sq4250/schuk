# 设备管理器 (Device Manager)

设备管理器用于把业务代码和底层设备实例解耦。

上层模块不需要关心某个电机接在哪个 PWM 通道、某个 IMU 走哪路 SPI，只需要通过 `device_get()` 取得句柄，再调用对应模块的标准接口。

---

## 当前设计

### 1. 统一句柄

所有设备统一通过 `device_handle_t` 暴露：

```c
struct device_handle_t {
    void *device;
    device_id_t type;
};
```

### 2. 统一注册

`device_init(device_manager_t *manager)` 会把 `device_manager_t` 中已经实例化好的对象绑定到全局句柄表。

当前主要设备 ID 定义见 `device_types.h`：

- `DEVICE_MOTOR_LF`
- `DEVICE_MOTOR_LB`
- `DEVICE_MOTOR_RF`
- `DEVICE_MOTOR_RB`
- `DEVICE_IMU`
- `DEVICE_COMM`
- `DEVICE_LOG_LINK`
- `DEVICE_DISPLAY`
- `DEVICE_VL53L0X`
- `DEVICE_TFMINI`
- `DEVICE_PMW3901`

### 3. 当前设备对象布局

当前 `device_manager_t` 包含：

```c
typedef struct
{
    motor_obj_t motor_lf;
    motor_obj_t motor_lb;
    motor_obj_t motor_rf;
    motor_obj_t motor_rb;
    imu_obj_t imu;
    data_link_t comm;
    data_link_t log_link;
    vl53l0x_obj_t vl53l0x;
    tfmini_obj_t tfmini;
    pmw3901_obj_t pmw3901;
} device_manager_t;
```

其中：

- `comm` 是通用通信链路槽位
- `log_link` 是当前单独给日志/`printf_redirect` 使用的链路槽位
- `VL53L0X`、`TFmini`、`PMW3901` 虽然都在 manager 里有位置，但是否可用取决于当前核是否实际初始化了对应对象

### 4. 当前双核实际情况

当前仓库里的主线实现并不是“两核都完整维护一套 device_manager”。

实际情况是：

- `CM7_0` 在 `init_cm7_0.c` 中初始化并注册了 IMU、TFmini、四路电机、日志链路等对象
- `CM7_1` 当前在 `init_cm7_1.c` 中只直接初始化 camera / TFT，没有调用 `device_init()` 去注册一套本地设备表

所以这里要把 `device_manager` 理解成：

> 当前核如果选择使用统一设备表，就把本核已初始化对象挂进去。

它不是跨核共享对象池。

跨核业务数据在当前项目里主要通过 `code/system/shared_memory/` 传递，而不是依赖 `device_get()` 跨核取对象。

---

## 当前初始化方式

当前工程已经拆分为两个初始化入口：

- `system_init_cm7_0()`
- `system_init_cm7_1()`

### CM7_0 当前主线示例

```c
static device_manager_t g_cm7_0_manager;

static void system_device_init_cm7_0(void)
{
    g_cm7_0_manager.imu = imu_init(...);
    g_cm7_0_manager.tfmini = tfmini_init(...);

    g_cm7_0_manager.motor_rb = motor_init(...);
    g_cm7_0_manager.motor_lb = motor_init(...);
    g_cm7_0_manager.motor_rf = motor_init(...);
    g_cm7_0_manager.motor_lf = motor_init(...);

    device_init(&g_cm7_0_manager);
}
```

当前 `CM7_0` 里，日志链路也会单独初始化并绑定到 `printf_redirect`。

### CM7_1 当前主线情况

当前 `CM7_1` 没有通过 `device_manager` 注册 IMU / VL53L0X / 其他传感器对象，而是直接做：

```c
mt9v03x_init();
tft180_init();
tft180_clear();
```

如果以后要把 `CM7_1` 的设备也统一纳入 `device_manager`，那属于后续扩展，不是当前主线实现。

---

## 使用方法

### 获取句柄

```c
device_handle_t *motor_lf = device_get(DEVICE_MOTOR_LF);
device_handle_t *imu_dev = device_get(DEVICE_IMU);
device_handle_t *tfmini_dev = device_get(DEVICE_TFMINI);
```

### 调用设备接口

```c
motor_set_duty(motor_lf, 200);

imu_data_t imu_data = imu_get_data(imu_dev);

uint16 distance = tfmini_get_distance(tfmini_dev);
```

---

## 推荐约定

1. 设备对象只在初始化阶段实例化一次。
2. 业务层优先保留 `device_handle_t *`，不要到处传具体底层对象类型。
3. `device_get()` 只表示“从当前全局设备表按 ID 取句柄”，不是跨核通信工具。
4. 跨核业务数据优先走 `code/system/shared_memory/`。
5. 若设备当前未完成初始化，上层在使用前仍应检查 `handle`、`handle->device` 以及 `handle->type`。

---

## 说明

- `device_init()` 当前实现是把 manager 中的对象地址静态绑定到 `handles[DEVICE_COUNT]`，查询成本是 O(1)。
- `DEVICE_COMM` 与 `DEVICE_LOG_LINK` 都会在 `device_init()` 中调用 `data_link_attach()`。
- 文档中的 `CM7_1` 设备注册模式如果出现，应理解为可选模式或未来扩展，不代表当前仓库主线已经这样实现。
