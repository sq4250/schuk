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
// 通过外部传入的 ops（具体设备驱动）初始化链路对象
uint8_t data_link_init(data_link_t *link, const data_link_ops_t *ops);

// 发送数据块
uint32_t data_link_send(data_link_t *link, const uint8_t *buff, uint32_t len);

// 轮询读取数据块
uint32_t data_link_read(data_link_t *link, uint8_t *buff, uint32_t len);

// 挂载异步接收回调（UART 中断触发）
void data_link_set_rx_callback(data_link_t *link, link_rx_callback_t cb);
```

各具体设备的 `xxx_init()` 均直接返回已初始化好的 `data_link_t` 对象，无需额外调用 `data_link_init`。

---

## 使用示例

### 初始化（选择一种设备）

```c
#include "bluetooth_ch9141/bluetooth_ch9141.h"
#include "wifi_spi/wifi_spi.h"

// 方案 A：蓝牙
data_link_t comm = bluetooth_ch9141_init(
    UART_2, 115200,
    UART2_TX_P10_5, UART2_RX_P10_6,
    P10_2  // RTS 引脚
);

// 方案 B：WiFi SPI（切换只需改这一行）
data_link_t comm = wifi_spi_init(
    SPI_3, 30*1000*1000,
    SPI3_SCLK_P22_3, SPI3_MOSI_P22_0, SPI3_MISO_P22_1,
    P22_2,  // CS
    P15_8,  // INT
    P23_1   // RST
);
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
device_manager_t manager = {
    .imu  = imu_init(imu660ra_get_ops(), SPI_0, ...),
    .comm = wifi_spi_init(SPI_3, ...),   // 切换设备只改这里
};
```

切换通信硬件后，receiver、printf 重定向等上层模块**完全不需要修改**。
