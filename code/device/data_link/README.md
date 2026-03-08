# 数据链路驱动层 (Data Link)

统一的通信外设抽象层，设计与 IMU 驱动一致，通过 **VTable** 实现多态。  
上层代码（receiver、printf 重定向）只依赖 `data_link_t`，切换通信模块无需改动业务逻辑。

---

## 支持的设备

| 目录 | 设备 | 接口 |
|---|---|---|
| `bluetooth_ch9141/` | 逐飞 CH9141 蓝牙模块 | UART + RTS 流控 |
| `wifi_uart/` | WiFi 透传模块（UART 版） | UART + RTS 流控 |
| `wireless_uart/` | 逐飞无线串口模块 | UART + RTS 流控 |
| `wifi_spi/` | 逐飞 WiFi SPI 模块 | SPI 轮询 |

---

## API 说明

```c
// 通过外部传入的 ops + cfg 创建并初始化链路对象
data_link_t data_link_init(const data_link_ops_t *ops, const void *cfg);

// 发送数据块
uint32 data_link_send(data_link_t *link, const uint8 *buff, uint32 len);

// 轮询读取数据块
uint32 data_link_read(data_link_t *link, uint8 *buff, uint32 len);

// 挂载异步接收回调（UART 中断触发）
void data_link_set_rx_callback(data_link_t *link, link_rx_callback_t cb);
```

各具体设备统一提供 `xxx_get_ops()` 与对应 `xxx_config_t`，由 `data_link_init()` 完成对象创建与初始化。

---

## 使用示例

### 初始化（选择一种设备）

```c
#include "bluetooth_ch9141/bluetooth_ch9141.h"
#include "wifi_spi/wifi_spi.h"

// 方案 A：蓝牙
ch9141_config_t bt_cfg = {
    .uart_index = UART_2,
    .baud_rate  = 115200,
    .tx_pin     = UART2_TX_P10_5,
    .rx_pin     = UART2_RX_P10_6,
    .rts_pin    = P10_2,
};
data_link_t comm = data_link_init(bluetooth_ch9141_get_ops(), &bt_cfg);

// 方案 B：WiFi SPI（切换只需改 ops 与 cfg）
wifi_spi_config_t spi_cfg = {
    .spi_index = SPI_3,
    .spi_speed = 30 * 1000 * 1000,
    .sck_pin   = SPI3_SCLK_P22_3,
    .mosi_pin  = SPI3_MOSI_P22_0,
    .miso_pin  = SPI3_MISO_P22_1,
    .cs_pin    = P22_2,
    .int_pin   = P15_8,
    .rst_pin   = P23_1,
};
data_link_t comm = data_link_init(wifi_spi_get_ops(), &spi_cfg);
```

### 发送 / 接收

```c
// 发送
uint8_t buf[] = {0x01, 0x02, 0x03};
data_link_send(&comm, buf, sizeof(buf));

// 轮询读取
uint8_t rx_buf[64];
uint32_t received = data_link_read(&comm, rx_buf, sizeof(rx_buf));

// 挂载中断回调（UART 设备适用）
data_link_set_rx_callback(&comm, my_rx_handler);
```

### Printf 重定向

```c
#include "printf_redirect.h"

// 绑定后，printf 输出将从对应通信接口发出
printf_redirect_bind(&comm);
printf("Hello from IMU: %.2f\n", data);
```

---

## 与 Device Manager 集成

```c
// init.c
wifi_spi_config_t comm_cfg = {
    .spi_index = SPI_3,
    // ...
};

device_manager_t manager = {
    .imu  = imu_init(imu660ra_get_ops(), SPI_0, ...),
    .comm = data_link_init(wifi_spi_get_ops(), &comm_cfg),
};
```

切换通信硬件后，receiver、printf 重定向等上层模块**完全不需要修改**。
