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
| `uart_link/` | 通用 UART 数据链路 | UART |

---

## API 说明

```c
// 通过外部传入的 ops + cfg 创建并初始化链路对象
data_link_t data_link_init(const data_link_ops_t *ops, const void *cfg);

// 发送数据块
uint32 data_link_send(data_link_t *link, const uint8 *buff, uint32 len);

// 轮询读取数据块
uint32 data_link_read(data_link_t *link, uint8 *buff, uint32 len);

// 在最终实例地址稳定后注册 UART ISR 路由（UART 类链路适用）
void data_link_attach(data_link_t *link);

// UART 接收中断统一入口：在对应 uartX_isr 中调用
void data_link_uart_isr(uart_index_enum uart_index);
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

// 若是 UART 链路，初始化后将实例注册到 ISR 路由
data_link_attach(&comm);
```

对于 UART 类链路，推荐流程是：`uartX_isr -> data_link_uart_isr() -> 驱动 FIFO -> data_link_read()`。
对于 SPI 类链路，`data_link_read()` 内部直接完成轮询/搬运，上层 `receiver` 无需区分来源。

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
// 设备初始化阶段示例
wifi_spi_config_t comm_cfg = {
    .spi_index = SPI_3,
    // ...
};

device_manager_t manager = {
    .imu  = imu_init(imu660ra_get_ops(), SPI_0, ...),
    .comm = data_link_init(wifi_spi_get_ops(), &comm_cfg),
};
```

当前项目里 `printf_redirect` 主要绑定的是 `log_link`，`receiver` 则按具体接入方式绑定对应的 `data_link_t`。
切换通信硬件后，只要上层继续依赖 `data_link_t` 抽象，业务解析逻辑通常不需要修改。
