# Pilot 

本目录负责业务代码与跨平台适配，当前支持 `TC264` 和 `CYT4BB7`。

底层库说明见 `../libraries/README.md`。

---

## 架构概览

```text
[串口数据包]
     |
 (Receiver 解析) <-----------------------------------+
     |                                               |
 (RTE 消息总线) (暂时弃用)                                (调参指令写入)
     |
 (balance.c 等姿态算法，结算力矩)
     |
 (device_manager -> 电机句柄 -> 输出 PWM)
```

### 核心分层

| 层级 | 目录 | 说明 |
|---|---|---|
| 设备层 | `code/device/` | IMU、电机、通信驱动，统一由 `device_manager` 管理 |
| 系统层 | `code/system/` | Receiver 协议解析、RTE 消息总线、初始化流程 |
| 算法层 | `code/algo/` | 姿态估计（EKF）、平衡/转向 PID 控制 |

---

## 目录结构

```text
project/
  code/
    algo/      # 控制算法与滤波
    device/    # 设备抽象与业务侧设备封装
    system/    # 初始化、消息总线、状态与调试
    utils/     # 通用工具
  user_tc264/  # TC264 入口与中断配置
  user_cyt4bb7/# CYT4BB7 入口与中断配置
  iar/         # IAR 工程文件与配置
```

---

## 使用方式

1. 在工作区根目录创建 `libraries/` 并放入所需的底层库。支持TC264和CYT4BB7平台。
2. 根据底层库需求，放置业务代码，避免编译时路径问题。
3. 根据目标平台选择入口（`user_tc264/` 或 `user_cyt4bb7/`），修改 `system/platform.h`中的`ZF_PLATFORM_SELECT`宏定义。如：
```cpp
// 支持 CYT4BB7
#ifndef ZF_PLATFORM_SELECT
    #define ZF_PLATFORM_SELECT ZF_PLATFORM_SELECT_CYT4BB7
#endif

或
// 支持 TC264
#ifndef ZF_PLATFORM_SELECT
    #define ZF_PLATFORM_SELECT ZF_PLATFORM_SELECT_TC264
#endif
```

---

## 代码规范（类型与易变性）

1. 类型统一使用 `zf_common_typedef`：优先 `uint8/uint16/uint32`、`int8/int16/int32`。
2. `vuint/vint` 仅用于 ISR 共享、DMA/硬件异步更新、寄存器访问。
3. 函数参数/返回值、普通局部变量、单上下文状态变量不要使用 `vuint/vint`。
4. `volatile` 不保证原子性，多字节共享读改写仍需临界区保护。

---

## 开发计划

- [ ] 适配 CYT4BB7（需加入双核通信）
- [ ] 引入系统故障保护（Failsafe）：软看门狗、链路心跳检测、IMU 离线急停
- [ ] 扩展控制环：定高环 + 定点环，集成视觉处理模块
- [ ] 修改 stp23l 驱动，适配新串口通信逻辑
- [ ] 加入系统状态检测和日志采集。目前state没用的
- [ ] 目前上位机传参逻辑和mcu端可能对不上。需要更改。原因是正在修改高度环控制逻辑。