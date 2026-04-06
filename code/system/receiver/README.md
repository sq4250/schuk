# Receiver Module

`receiver` 负责从单个 `data_link_t` 拉取字节流、解析协议帧，并把结果下发给 `dispatcher`。
每个 `receiver_t` 只绑定一个链路；如果同时有多个串口或链路输入，就创建多个 `receiver_t`，再通过管理器统一轮询。

## 当前协议

- 帧头：`0xAA 0x55`
- 校验：对 `[cmd][len][payload...]` 做逐字节异或
- 应答帧：`0xBB 0x66 [cmd] [status] [checksum]`

当前支持的命令：

- `0x01`：系统控制，payload 1 字节，`motor_enabled`
- `0x10`：PID 参数，payload 42 字节，包含 `loop_enabled`
- `0x11`：姿态角 bias，payload 12 字节，依次为 `roll_bias / pitch_bias / yaw_bias`
- `0x12`：高度控制，payload 4 字节，`target_height`
- `0x13`：Pilot 参数，payload 4 字节，`hover_duty`

当前实现同时兼容旧版 41 字节 PID payload：若未携带 `loop_enabled`，下位机默认该环为启用状态。

## 当前处理流程

`receiver` 本身不关心底层链路是 UART、SPI 还是其他实现，只依赖 `data_link_t` 抽象：

1. 从绑定链路通过 `data_link_read()` 拉取字节流
2. 按接收状态机拼帧
3. 校验通过后按 `cmd` 分发到对应处理函数
4. 通过 `dispatcher_*` 接口把结果写入业务层
5. 回发 ACK

当前命令分发包括：

- `dispatcher_set_sys_cmd()`
- `dispatcher_set_pid()`
- `dispatcher_set_attitude_bias()`
- `dispatcher_set_height()`
- `dispatcher_set_pilot()`

## 推荐接收流程

### UART 链路

- `uartX_isr()` 中调用链路侧 ISR 接收函数
- `data_link` 驱动把收到的字节写入各自实例的 FIFO
- 后台循环调用 `receiver_service()` 或 `receiver_service_all()`
- `receiver` 从 `data_link_read()` 拉数据并独立解析

### 其他链路

- 后台循环直接调用 `receiver_service()`
- `receiver` 无需区分底层来自 UART、SPI 或其他实现
- 只要底层提供 `data_link_t` 接口即可复用同一套解析逻辑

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

## 当前接口

```c
uint8 receiver_init(receiver_t *receiver, data_link_t *link);
void receiver_service(receiver_t *receiver);
void receiver_poll_task(receiver_t *receiver);

uint8 receiver_manager_register(receiver_t *receiver);
void receiver_manager_clear(void);
void receiver_service_all(void);

receiver_state_enum receiver_get_state(receiver_t *receiver);
void receiver_reset(receiver_t *receiver);
```

## 说明

- `receiver_poll_task()` 当前只是 `receiver_service()` 的兼容别名。
- 每个 `receiver_t` 都有独立 buffer、长度状态和解析状态机。
- 如果 payload 长度非法、校验失败或命令不支持，会返回错误 ACK。
- 本文档只描述当前仓库里的协议与解析实现，不再额外声明未在仓库内核实的上位机路径。
