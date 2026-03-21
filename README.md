# Pilot

本目录负责业务代码与跨平台适配，当前主要维护 `CYT4BB7` 双核版本，同时保留 `TC264` 入口结构。

底层库说明见 `../libraries/README.md`。

---

## 架构概览

当前 `CYT4BB7` 采用双核分工：

- `CM7_0`：控制环、接收机解析、主控逻辑、电机输出
- `CM7_1`：IMU、TOF、姿态解算、Z 轴速度滤波等外设与感知任务

两核之间当前存在两类跨核数据通道：已有传感器链路仍通过 `RTE` 共享快照；新的业务共享数据统一通过 `code/system/shared_memory/` 的 latest-only 接口传递。
日志链路单独通过 `printf_redirect` 转发，不和业务共享内存混用。
`shared_memory` 的具体使用方式见 `code/system/shared_memory/README.md`。

```text
CM7_1:
  IMU / TOF -> attitude / zvel_esti -> RTE(shared RAM)
  other business data -> shared_memory(latest-only)

CM7_0:
  receiver -> pilot / balance / turn / height -> motor
                        ^                 ^
                        |                 |
                     RTE read       latest read
```

### 核心分层

| 层级 | 目录 | 说明 |
|---|---|---|
| 设备层 | `code/device/` | IMU、电机、TOF、串口链路等设备封装，由 `device_manager` 统一管理 |
| 系统层 | `code/system/` | 初始化流程、共享内存、Receiver、调试与状态管理 |
| 算法层 | `code/algo/` | 姿态估计、速度滤波、平衡/转向/高度控制 |
| 平台入口 | `user_cyt4bb7/` | 双核 `main`、ISR、平台入口代码 |
| 工程配置 | `iar/` | IAR 工程与链接配置 |

---

## 目录结构

```text
project/
  code/
    algo/          # 控制算法与滤波
    device/        # 设备抽象与业务侧设备封装
    system/        # 初始化、共享内存、状态与调试
    utils/         # 通用工具
  user_tc264/      # TC264 入口与中断配置
  user_cyt4bb7/    # CYT4BB7 双核入口与 ISR
  iar/             # IAR 工程文件与配置
```

---

## CYT4BB7 双核约定

### 初始化入口

当前不再使用单一 `system_init()`，而是拆分为：

- `system_init_cm7_0()`：初始化 0 核所需电机、接收机、控制算法与控制 PIT
- `system_init_cm7_1()`：初始化 1 核所需 IMU、TOF、姿态解算、速度滤波与采样 PIT

对应实现位于：

- `code/system/initial/init_cm7_0.c`
- `code/system/initial/init_cm7_1.c`

### 双核通信

- `CM7_1` 周期性写入 `attitude` / `tof` / `zvel_esti`
- `CM7_0` 通过 `attitude_get_sample()`、`zvel_esti_read*()`、`height` 读 TOF 快照
- 现有传感器链路仍走 `RTE`，暂不影响现有业务
- 新增业务共享数据统一走 `code/system/shared_memory/`，采用单写者 latest-only 快照语义，旧值允许直接覆盖
- `printf/system_log` 单独走日志链路，不复用业务共享内存接口

### 缓存说明

`CM7_0` 与 `CM7_1` 当前保持 `DCache` 开启。`code/system/shared_memory/` 在读写 latest-only 快照时会显式执行 `clean/invalidate`，保证最新数据跨核可见。

---

## 使用方式

1. 在工作区根目录准备 `libraries/`，放入当前工程依赖的底层库。
2. 根据目标平台修改 `code/system/platform.h` 中的 `ZF_PLATFORM_SELECT`。
3. `CYT4BB7` 下分别编译两个 IAR 工程：
   - `iar/project_config/cyt4bb7_cm_7_0.ewp`
   - `iar/project_config/cyt4bb7_cm_7_1.ewp`
4. 下载两核程序后联调，优先确认 `CM7_1` 采样任务是否在运行，再看 `CM7_0` 控制输出。

---

## 代码规范

1. 类型统一使用 `zf_common_typedef`：优先 `uint8/uint16/uint32`、`int8/int16/int32`。
2. `volatile` 只用于 ISR 共享、DMA/硬件异步更新、寄存器访问。
3. 普通局部变量、函数参数、单上下文状态变量不要滥用 `volatile`。
4. 新增多字节共享数据不要依赖裸全局变量，优先走 `shared_memory` 的 latest-only 快照接口。

---

## 当前状态

- [x] 适配 `CYT4BB7` 双核分工
- [x] 拆分 `CM7_0 / CM7_1` 初始化流程
- [x] 引入 `shared_memory` latest-only 共享快照模块，业务数据与日志链路分离
- [ ] 引入系统故障保护（Failsafe）：软看门狗、链路心跳检测、IMU 离线急停
- [ ] 扩展控制环：定高环 + 定点环，集成视觉处理模块
- [ ] 完善系统状态检测与日志采集
