# Receiver Module

该模块用于接收外部传来的指令和参数（例如上位机下发的 PID 参数），并结合 `RTE`（Run-Time Environment）系统将参数下发至对应节点。
目前模块已通过**条件编译**支持两种底层物理通信链路，以满足不同场景的开发需求。

## 通信模式配置 (切换说明)

在 `receiver.h` 文件的开头区域，可以通过修改宏 `RECEIVER_COMM_MODE` 在以下两种模式之间进行切换：

```c
#define RECEIVER_MODE_UART      0   // 原有串口透传模式
#define RECEIVER_MODE_WIFI_SPI  1   // 新 wifi_spi 模块模式

// ---- 请在此处选择实际使用的通信模式 ----
#define RECEIVER_COMM_MODE      RECEIVER_MODE_WIFI_SPI
```

### 模式 1：WIFI_SPI 模式 (默认)
当选择 `RECEIVER_MODE_WIFI_SPI` 时：
- 数据收发将接驳到 `device_manager` 所管理的 `DEVICE_WIFI_SPI` 驱动上。
- **触发机制**：由于无法直接使用串口中断接收字节，此模式开放了周期性任务函数 `receiver_task(void)`。
- **使用建议**：推荐将 WiFi 模块的 `int_pin`（中断引脚）接入单片机的外部中断 (EXTI)，在中断服务函数（如 `user/isr.c` 内的 `exti_chx_chy_isr`）中判断标志位后调用 `receiver_task()`。如果暂时不用硬件中断引脚，也可放入 `cpu0_main.c` 的 `while(TRUE)` 循环内轮询调用。

### 模式 2：UART 模式 (串口透传)
当选择 `RECEIVER_MODE_UART` 时：
- 数据收发将接驳到 `zf_device_wireless_uart` 驱动上（即纯串口透传架构）。
- **触发机制**：自动恢复以前的串口中断读字节函数 `receiver_uart_callback(void)`，可在对应的 `user/isr.c` 串口接收中断 (`uart_rx_isr`) 中调用它。在此场景下不需要显式地调用 `receiver_task()` 轮询。