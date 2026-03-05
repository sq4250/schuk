# Data Link 通信驱动层

`code/device/data_link/` 是项目对通信外设的统一抽象驱动层，设计上与 IMU 驱动保持一致。

## 核心接口

```c
// data_link.h
typedef struct {
    uint8_t  (*init)(void *obj_data);
    uint32_t (*send)(void *obj_data, const uint8_t *buff, uint32_t len);
    uint32_t (*read)(void *obj_data, uint8_t *buff, uint32_t len);
    void     (*set_rx_cb)(void *obj_data, link_rx_callback_t cb);
} data_link_ops_t;

typedef struct {
    uint8_t status;
    uint64_t obj_data[256];     // 2KB 对象存储区（含 WIFI SPI 的 1KB FIFO）
    const data_link_ops_t *ops;
    link_rx_callback_t rx_cb;
} data_link_t;
```

## 支持的设备

| 目录 | 设备 | 接口类型 |
|---|---|---|
| `bluetooth_ch9141/` | 逐飞 CH9141 蓝牙模块 | UART + RTS 流控 |
| `wifi_uart/` | WiFi 透传模块（UART 版） | UART + RTS 流控 |
| `wireless_uart/` | 逐飞无线转串口模块 | UART + RTS 流控 |
| `wifi_spi/` | 逐飞 WiFi SPI 模块 | SPI 轮询 |

## 初始化方式

所有设备的 `xxx_init()` 均返回 `data_link_t` 值，与 `motor_init()` / `imu_init()` 完全一致，可直接填入 `device_manager_t`：

```c
// init.c
device_manager_t manager = {
    .imu  = imu_init(imu660ra_get_ops(), SPI_0, ...),
    .comm = wifi_spi_init(SPI_3, 30*1000*1000,
                          SPI3_SCLK_P22_3, SPI3_MOSI_P22_0, SPI3_MISO_P22_1,
                          P22_2, P15_8, P23_1),
    // 或切换为蓝牙:
    // .comm = bluetooth_ch9141_init(UART_2, 115200, UART2_TX_P10_5, UART2_RX_P10_6, P10_2),
};
```

切换通信硬件只需更改 `.comm = xxx_init(...)` 这一行，其余代码（receiver、printf 重定向）完全不动。

## Printf 重定向

`printf` 的输出通道可在运行时动态绑定：

```c
// 在 init.c 初始化之后
data_link_t *comm = (data_link_t *)device_get(DEVICE_COMM)->device;
printf_redirect_bind(comm);

// 此后 printf("Hello") 会从对应的通信接口发出
```

`printf_redirect.h/.c` 位于 `code/system/printf_redirect/`。

## 上层使用

```c
// Receiver 接入示例（UART 中断驱动）
receiver_init(&my_receiver, comm);    // 自动挂载 rx_cb 到 UART 中断

// Receiver 接入示例（SPI 轮询驱动）
// 在主循环中定期调用:
receiver_poll_task(&my_receiver);
```
