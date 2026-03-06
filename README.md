# Pilot-TC264 智能车控制系统

基于 **TC264 多核主控**的智能平衡/差速控制车项目。采用高内聚低耦合的分层架构，从顶层业务逻辑到底层硬件驱动全面解耦，支持跨平台复用（TC264 / CYT4BB7）。

---

## 架构概览

```
[串口数据包]
     │
 (Receiver 解析) ←───────────────────────────────────┐
     │                                               │
 (RTE 消息总线)                                 (调参指令写入)
     │                                                               
 (balance.c 等姿态算法，结算力矩)                               
     │
 (device_manager → 电机句柄 → 输出 PWM)
```

### 核心分层

| 层级 | 目录 | 说明 |
|---|---|---|
| **设备层** | `code/device/` | IMU、电机、通信驱动，统一由 `device_manager` 管理 |
| **系统层** | `code/system/` | Receiver 协议解析、RTE 消息总线、初始化流程 |
| **算法层** | `code/algo/` | 姿态估计（EKF）、平衡/转向 PID 控制 |

---

## 使用方法

`code/` 目录是与硬件平台无关的通用代码层，适配 TC264 和 CYT4BB7。移植至新平台时，将 `code/` 整体复制到对应逐飞库的 `code/` 目录，并删除以下文件及`zf_common_headfile.h`中对应的头文件引用。

```files
zf_device_ble6a20.h\.c
zf_device_bluetooth_ch9141.h\.c
zf_device_gnss.h\.c
zf_device_icm20602.h\.c
zf_device_imu660ra.h\.c
zf_device_imu660rb.h\.c
zf_device_imu660rx.h\.c
zf_device_imu963ra.h\.c
zf_device_ips114.h\.c
zf_device_ips200.h\.c
zf_device_ips200pro.h\.c
zf_device_tft180.h\.c
zf_device_key.h\.c
zf_device_oled.h\.c
zf_device_uart_receiver.h\.c
zf_device_wifi_uart.h\.c
zf_device_wifi_spi.h\.c
zf_device_wireless_uart.h\.c

zf_components/*


```

值得注意的是，为了保持跨平台一致性，调试输出统一走 `printf` 链路，由 `code/system/printf_redirect/printf_redirect.c` 负责标准输入输出重定向。

当前职责划分如下：

- `data_link_init(...)` 负责初始化底层通信通道（如 `uart_link`）
- `printf_redirect_bind(...)` 负责把 `printf` 绑定到目标 `data_link` 通道
- `zf_common_debug` 只负责调试信息组织与发送入口，不再维护独立的 `__write/__read` 实现

实际调试过程中我们发现，CYT4BB7平台下，printf 很可能走的是 `__write` 而不是 `_write`，因此我们`printf_redirect.c` 同时提供 `__write -> _write` 转发；在 TC264 下仍通过统一的 `_write/fputc` 路径输出。两平台最终都落到同一套 `data_link_send(...)` 发送逻辑。


---

## 代码规范（类型与易变性）

为保证跨平台一致性与可维护性，项目统一采用以下规则：

### 1) 基础类型统一使用 `zf_common_typedef`

- 优先使用：`uint8/uint16/uint32/uint64`、`int8/int16/int32/int64`
- 避免在业务代码中混用：`uint8_t/uint32_t` 等 `stdint` 类型别名
- 新增模块和接口（函数参数、返回值、结构体字段）默认按上述类型声明

### 2) `vuint/vint` 仅用于“确实需要 volatile”的对象

- `vuint* / vint*` 本质上是 `volatile` 类型别名
- 仅在以下场景使用：
    - 变量会被中断（ISR）与主循环同时访问
    - 变量会被 DMA / 硬件异步更新
    - 内存映射寄存器访问

### 3) 以下场景不要使用 `vuint/vint`

- 函数参数与返回值
- 普通局部变量、临时计算变量
- 仅在单一上下文访问的状态变量
- 配置类参数（如波特率、长度、引脚号）

### 4) 注意事项

- `volatile` 只能保证“每次都从内存读写”，不保证原子性
- 对共享多字节变量或读改写逻辑，仍需临界区保护（如关中断/锁）

### 5) 本项目示例约定

- `stp23l` 的帧同步序号（ISR 与主循环共享）使用 `vuint8`
- 通信缓冲、长度、状态返回值等常规数据使用 `uint8/uint32`

---

## 开发计划

- [ ] 适配 CYT4BB7（需加入双核通信）
- [ ] 修改电机驱动，适配带方向脚的电机
- [ ] 测试 IMU660RC 驱动
- [ ] 引入系统故障保护（Failsafe）：软看门狗、链路心跳检测、IMU 离线急停
- [ ] 扩展控制环：定高环 + 定点环，集成视觉处理模块
- [ ] 修改stp23l驱动，适配新串口通信逻辑