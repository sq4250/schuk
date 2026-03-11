# IMU 驱动 (IMU Driver)

统一的 IMU 抽象层，通过 **VTable（函数指针表）** 实现多态，支持一键切换底层传感器芯片，上层代码无需改动。

---

## 支持的传感器

| 目录 | 芯片 | 接口 |
|---|---|---|
| `imu660ra/` | BMI160 兼容 IMU660RA | SPI |
| `imu660rb/` | IMU660RB | SPI |
| `imu660rc/` | IMU660RC | SPI |
| `imu963ra/` | IMU963RA（9轴）| SPI |
| `icm20602/` | InvenSense ICM-20602 | SPI |
| `icm42688/` | InvenSense ICM-42688 | SPI |

---

## 数据结构

```c
// 读取结果
typedef struct {
    float accel_x, accel_y, accel_z; // 加速度 (m/s²)
    float gyro_x,  gyro_y,  gyro_z;  // 角速度 (°/s)
} imu_data_t;

// 安装轴方向枚举（用于坐标系对齐）
typedef enum {
    IMU_AXIS_X_POS, IMU_AXIS_X_NEG,
    IMU_AXIS_Y_POS, IMU_AXIS_Y_NEG,
    IMU_AXIS_Z_POS, IMU_AXIS_Z_NEG,
} imu_axis_enum;
```

---

## API 说明

```c
// 初始化，传入具体传感器的 ops 和 SPI 引脚，返回 IMU 对象
imu_obj_t imu_init(const imu_ops_t *ops,
                   spi_index_enum spi,
                   spi_sck_pin_enum sck, spi_mosi_pin_enum mosi,
                   spi_miso_pin_enum miso, gpio_pin_enum cs);

// 获取一次加速度 + 陀螺仪数据
imu_data_t imu_get_data(device_handle_t *handle);

// 陀螺仪零偏校准（静止放置后调用，采样若干次取均值）
void imu_init_offset(device_handle_t *handle);

// 从数据中去除零偏
void imu_remove_offset(device_handle_t *handle, imu_data_t *data);

// 设置传感器物理安装方向，内部自动建立旋转矩阵
// 映射到标准坐标系：X 正前，Y 正左，Z 正上
void imu_set_orientation(imu_obj_t *imu,
                         imu_axis_enum forward_axis,
                         imu_axis_enum up_axis);
```

---

## 使用示例

```c
#include "imu.h"
#include "imu660ra/imu660ra.h" // 选择具体传感器

// 1. 初始化（切换传感器只需替换 imu660ra_get_ops()）
imu_obj_t my_imu = imu_init(
    imu660ra_get_ops(),
    SPI_0,
    SPI0_SCK_P15_3, SPI0_MOSI_P15_4, SPI0_MISO_P15_5,
    P15_6
);

// 2. 设置安装方向（传感器印字朝前朝上时一般不需要）
imu_set_orientation(&my_imu, IMU_AXIS_X_POS, IMU_AXIS_Z_POS);

// 3. 零偏校准（静置时调用一次）
imu_init_offset(&imu_handle);

// 4. 主循环读取数据
void app_loop(void)
{
    imu_data_t data = imu_get_data(&imu_handle);
    imu_remove_offset(&imu_handle, &data);

    float pitch_rate = data.gyro_x; // °/s
    float accel_z    = data.accel_z; // m/s²
}
```

---

## 切换传感器

只需替换 `imu_init` 的第一个参数：

```c
// 使用 ICM-42688
#include "icm42688/icm42688.h"
imu_obj_t my_imu = imu_init(icm42688_get_ops(), SPI_0, ...);

// 使用 ICM-20602
#include "icm20602/icm20602.h"
imu_obj_t my_imu = imu_init(icm20602_get_ops(), SPI_0, ...);
```

其余所有读取、校准、方向设置代码**完全不变**。

---

## IMU660RC 配置示例

```c
#include "imu660rc/imu660rc.h"

imu660rc_config_t imu660rc_cfg;
imu660rc_get_default_config(&imu660rc_cfg);

imu660rc_cfg.quaternion_rate = IMU660RC_QUATERNION_120HZ;
imu660rc_cfg.gyro_lpf1_enable = 1;
imu660rc_cfg.acc_lpf2_enable = 1;
imu660rc_cfg.ctrl4_value = 0x08;
imu660rc_cfg.emb_func_cfg_value = 0x30;

imu660rc_set_default_config(&imu660rc_cfg);

imu_obj_t my_imu = imu_init(
    imu660rc_get_ops(),
    SPI_0,
    SPI0_SCK_P15_3, SPI0_MOSI_P15_4, SPI0_MISO_P15_5,
    P15_6
);
```

`quaternion_rate` 支持 `15/30/60/120/240/480Hz` 和 `DISABLE`。

---

## 陀螺仪阈值

`IMU_GYROSCOPE_THRESHOLD` 默认为 `5`（°/s），可用于判断设备是否处于静止状态。
