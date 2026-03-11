# Receiver Module

`receiver` 负责从单个 `data_link_t` 拉取字节流、解析协议帧，并把结果下发给 `dispatcher`。
每个 `receiver_t` 只绑定一个链路；如果同时有多个串口/链路输入，就创建多个 `receiver_t`，在后台统一轮询。

## 当前协议

- 帧头：`0xAA 0x55`
- 命令：
  - `0x01`：系统控制，payload 1 字节，`motor_enabled`
  - `0x10`：PID 参数，payload 42 字节，包含 `loop_enabled`
  - `0x11`：姿态角 bias，payload 12 字节，依次为 `roll_bias / pitch_bias / yaw_bias`
- 校验：对 `[cmd][len][payload...]` 做逐字节异或
- 应答帧：`0xBB 0x66 [cmd] [status] [checksum]`

这与上位机 `upper/upper_app/protocol.py` 保持一致。

当前实现同时兼容旧版 41 字节 PID payload：若未携带 `loop_enabled`，下位机默认该环为启用状态。

## 推荐接收流程

### UART 链路

- `uartX_isr()` 中调用 `data_link_uart_isr(UART_X)`
- `data_link` 驱动把收到的字节写入各自实例的 FIFO
- 后台循环调用 `receiver_service()` 或 `receiver_service_all()`
- `receiver` 从 `data_link_read()` 拉数据并独立解析

### SPI 链路

- 后台循环直接调用 `receiver_service()`
- `data_link_read()` 内部完成 SPI 轮询与缓存搬运
- `receiver` 无需区分底层是否来自 UART 或 SPI

## 多链路场景

推荐模式：

```c
receiver_t debug_receiver;
receiver_t comm_receiver;

receiver_init(&debug_receiver, &debug_link);
receiver_init(&comm_receiver, &comm_link);

receiver_manager_register(&debug_receiver);
receiver_manager_register(&comm_receiver);

while (true)
{
    receiver_service_all();
}
```

这样每条链路各自维护自己的半包、粘包和 ACK 上下文，不会串线。
