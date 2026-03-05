# Pilot-TC264 智能车控制系统

基于 **TC264 多核主控**的智能平衡/差速控制车项目。采用高内聚低耦合的分层架构，从顶层业务逻辑到底层硬件驱动全面解耦，支持跨平台复用（TC264 / CYT4BB7）。

---

## 架构概览

```
[串口数据包]
     │
 (Receiver 解析)
     │
 (RTE 消息总线)  ←──────────────────────────────────────────────────┐
     │                                                               │
 (balance.c 等姿态算法，结算力矩)                               (调参指令写入)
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

`code/` 目录是与硬件平台无关的通用代码层，适配 TC264 和 CYT4BB7。移植至新平台时，将 `code/` 整体复制到对应逐飞库的 `code/` 目录即可。

### 迁移说明：可删除的 ZFM 库文件

`code/` 已内置以下功能的替代实现，对应的逐飞原始文件可以安全删除：

**通信驱动**（已迁移至 `code/device/data_link/`）：
```
zf_device_ble6a20.c / .h
zf_device_bluetooth_ch9141.c / .h
zf_device_uart_receiver.c / .h
zf_device_wifi_spi.c / .h
zf_device_wifi_uart.c / .h
zf_device_wireless_uart.c / .h
```

**IMU 驱动**（已迁移至 `code/device/imu/`）：
```
zf_device_icm20602.c / .h
zf_device_imu660ra.c / .h
zf_device_imu660rb.c / .h
zf_device_imu660rc.c / .h
zf_device_imu660rx.c / .h
zf_device_imu933ra.c / .h
```

**应用组件**（`printf` 重定向已迁移至 `code/system/printf_redirect/`）：
```
libraries/zf_components/   ← 整个目录可删除
```

**系统调试模块**（已脱离底层驱动依赖，并被迁移至 `code/system/debug/`）：
```
libraries/zf_common/zf_common_debug.c / .h
```

---

## 开发计划

- [ ] 适配 CYT4BB7（需加入双核通信）
- [ ] 修改电机驱动，适配带方向脚的电机
- [ ] 测试 IMU660RC 驱动
- [ ] 引入系统故障保护（Failsafe）：软看门狗、链路心跳检测、IMU 离线急停
- [ ] 扩展控制环：定高环 + 定点环，集成视觉处理模块
- [ ] 修改stp23l驱动，适配新串口通信逻辑