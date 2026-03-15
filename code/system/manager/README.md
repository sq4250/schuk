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

`device_init(device_manager_t *manager)` 会把 `device_manager_t` 中已经实例化好的对象注册到全局设备表。

当前主要设备 ID 定义见 `device_types.h`：

- `DEVICE_MOTOR_LF`
- `DEVICE_MOTOR_LB`
- `DEVICE_MOTOR_RF`
- `DEVICE_MOTOR_RB`
- `DEVICE_IMU`
- `DEVICE_COMM`
- `DEVICE_DEBUG_UART`
- `DEVICE_DISPLAY`
- `DEVICE_VL53L0X`

### 3. 双核各自维护自己的设备树

当前 `CYT4BB7` 双核下：

- `CM7_0` 只注册控制相关设备，例如四路电机、调试串口
- `CM7_1` 只注册感知相关设备，例如 IMU、VL53L0X

也就是说，`device_manager` 是“当前核本地设备表”，不是跨核共享对象池。

跨核数据传递请走 `RTE`，不要试图在 0 核直接访问 1 核的 IMU / TOF 实例。

---

## 当前初始化方式

当前工程已经拆分为两个初始化入口：

- `system_init_cm7_0()`
- `system_init_cm7_1()`

### CM7_0 示例

```c
static device_manager_t g_cm7_0_manager;

static void system_device_init_cm7_0(void)
{
    g_cm7_0_manager.motor_rb =
        motor_init(MOTOR_TYPE_PWM_ONLY, TCPWM_CH03_P02_4, NC, 50, 500, 800, 0);

    g_cm7_0_manager.motor_lb =
        motor_init(MOTOR_TYPE_PWM_ONLY, TCPWM_CH12_P01_0, NC, 50, 500, 800, 0);

    g_cm7_0_manager.motor_rf =
        motor_init(MOTOR_TYPE_PWM_ONLY, TCPWM_CH11_P01_1, NC, 50, 500, 800, 0);

    g_cm7_0_manager.motor_lf =
        motor_init(MOTOR_TYPE_PWM_ONLY, TCPWM_CH13_P00_3, NC, 50, 500, 800, 0);

    device_init(&g_cm7_0_manager);
}
```

### CM7_1 示例

```c
static device_manager_t g_cm7_1_manager;

static void system_device_init_cm7_1(void)
{
    g_cm7_1_manager.imu = imu_init(imu660ra_get_ops(), SPI_1,
                                   SPI1_CLK_P12_2, SPI1_MOSI_P12_1,
                                   SPI1_MISO_P12_0, P12_3);

    g_cm7_1_manager.vl53l0x = vl53l0x_init(P19_0, P19_1, P19_2);

    device_init(&g_cm7_1_manager);
}
```

---

## 使用方法

### 获取句柄

```c
device_handle_t *motor_lf = device_get(DEVICE_MOTOR_LF);
device_handle_t *imu_dev = device_get(DEVICE_IMU);
device_handle_t *tof_dev = device_get(DEVICE_VL53L0X);
```

### 调用设备接口

```c
motor_set_duty(motor_lf, 200);

imu_data_t imu_data = imu_get_data(imu_dev);

uint16 distance = vl53l0x_read(tof_dev, NULL);
```

---

## 推荐约定

1. 设备对象只在初始化阶段实例化一次。
2. 业务层只保留 `device_handle_t *`，不要到处传具体底层对象类型。
3. 双核工程中，跨核访问一律走 `RTE`，不要把 `device_get()` 当作跨核通信工具。
4. 若设备未注册，`device_get()` 返回的句柄虽然存在，但上层仍应在使用前检查 `handle`、`handle->device` 以及 `handle->type`。

