# Polit Project

这是一个面向嵌入式飞控/视觉控制场景的项目，当前主线平台为 `CYT4BB7` 双核方案，并保留 `TC264` 的平台选择入口。

当前代码重点包括：

- `CM7_0` 上的日志、接收机、控制侧设备初始化与目标点消费
- `CM7_1` 上的摄像头采集、图像处理与目标点发布
- 双核之间基于 `shared_memory` 的三缓冲共享数据通道
- 姿态、高度、垂向速度估计与四电机混控相关算法

## 项目概览

当前主线运行流程如下：

```text
CM7_1:
  wait mt9v03x_finish_flag
    -> optional gray display
    -> image_binary / marker_detect
    -> shared_target_point_write(...)

CM7_0 main loop:
  receiver_service_all()
    -> shared_target_point_read(...)
    -> target_point_update()
    -> print rotate_comp result
```

其中：

- `CM7_1` 当前负责摄像头与 TFT 初始化、图像二值化、目标检测，并将目标点发布给 `CM7_0`
- `CM7_0` 当前负责日志、接收机轮询、共享目标点消费、旋转补偿结果输出，以及控制侧设备与算法初始化
- `attitude`、`zvel_esti`、`pilot` 等控制相关任务当前主要由 `init_cm7_0.c` 中配置的 PIT 周期任务驱动，而不是全部直接写在 `main_cm7_0.c` 前台循环里
- 日志链路通过 `printf_redirect` 绑定串口，不与业务共享内存混用

## 目录结构

```text
project/
  code/
    algo/                # 姿态解算、滤波、控制、图像处理、旋转补偿
    device/              # IMU、电机、测距、数据链路等设备封装
    system/              # 初始化、共享内存、日志、接收机、状态管理
  user_cyt4bb7/          # CYT4BB7 双核 main 与 ISR
  user_tc264/            # TC264 平台入口
  iar/                   # IAR 工程配置
  README.md
```

## 分层说明

| 层级 | 目录 | 说明 |
|---|---|---|
| 平台入口 | `user_cyt4bb7/` | 双核 `main`、中断入口、平台启动逻辑 |
| 系统层 | `code/system/` | 初始化、设备管理、日志、接收机、共享内存 |
| 设备层 | `code/device/` | 相机/IMU/电机/TFmini/数据链路等硬件适配 |
| 算法层 | `code/algo/` | 姿态解算、垂向速度估计、控制混控、滤波、视觉处理 |
| 工程配置 | `iar/` | `CYT4BB7` 双核 IAR 工程 |

## 当前双核分工

### CM7_0

入口见 [main_cm7_0.c](user_cyt4bb7/main_cm7_0.c)。

主要负责：

- 时钟与日志初始化
- `system_init_cm7_0()` 初始化控制侧设备与算法
- `receiver_service_all()` 接收机服务
- 读取共享目标点并执行 `target_point_update()`
- 输出旋转补偿相关数据

相关初始化实现见：

- [init_cm7_0.c](code/system/initial/init_cm7_0.c)

当前 `CM7_0` 初始化内容包括：

- 串口日志链路与 `printf_redirect`
- 接收机管理器
- IMU、TFmini、电机初始化
- `attitude` / `zvel_esti` / `pilot` 等算法初始化
- 多路 PIT 周期任务初始化

### CM7_1

入口见 [main_cm7_1.c](user_cyt4bb7/main_cm7_1.c)。

主要负责：

- 摄像头与 TFT 初始化
- 等待 `mt9v03x_finish_flag`
- 图像灰度显示、二值化、目标检测
- 将目标点通过共享内存发布给 `CM7_0`

相关初始化实现见：

- [init_cm7_1.c](code/system/initial/init_cm7_1.c)

当前 `CM7_1` 初始化比较轻量，主要就是 camera / TFT 初始化，没有像 `CM7_0` 一样通过 `device_manager` 注册一整套本地设备对象。

## 双核通信

当前双核业务数据通过 `code/system/shared_memory/` 提供的三缓冲共享机制传递：

- 当前实现是单生产者 / 单消费者三缓冲
- 读端按“是否有新数据”语义读取完整帧
- 生产者快于消费者时，中间帧可能被跳过
- 共享内存内部显式处理 cache clean/invalidate
- 日志链路与业务共享数据分离

详细说明见 [shared_memory README](code/system/shared_memory/README.md)。

## 主要模块

### 控制相关

- `code/algo/attitude/`：姿态解算，包含 `EKF`、`Madgwick`、`Mahony`、`SFLP` 等实现
- `code/algo/zvel_esti/`：垂向速度估计
- `code/algo/pilot/`：姿态、偏航、高度输出的综合混控
- `code/algo/pid/`：PID 基础实现
- `code/algo/filter/`：通用滤波模块
- `code/algo/rotate_comp/`：旋转补偿

`pilot` 模块说明见 [pilot README](code/algo/pilot/README.md)。

### 感知与视觉相关

- `code/algo/img_handler/marker_detection.c`：目标检测
- `CM7_1` 图像链路：采集 -> 二值化 -> 目标中心提取 -> 发布目标点

### 设备相关

- `code/device/imu/`：IMU 驱动适配
- `code/device/motor/`：电机输出封装
- `code/device/data_link/`：蓝牙 / Wi-Fi / 无线串口链路
- `code/device/tfmini/`：当前主线已接入的测距设备
- `code/device/pmw3901/`：光流相关设备，仓库中已有驱动，当前主线初始化里未启用
- `code/device/vl53l0x/`：测距相关设备，仓库中已有驱动，当前主线初始化里未启用

## 构建与使用

### 1. 平台选择

平台选择位于 [platform.h](code/system/platform.h)：

- `ZF_PLATFORM_SELECT_TC264`
- `ZF_PLATFORM_SELECT_CYT4BB7`

默认选择当前为：

```c
#define ZF_PLATFORM_SELECT ZF_PLATFORM_SELECT_CYT4BB7
```

### 2. IAR 工程

当前 `CYT4BB7` 双核工程文件：

- `iar/project_config/cyt4bb7_cm_7_0.ewp`
- `iar/project_config/cyt4bb7_cm_7_1.ewp`

仓库中还包含对应工作区/联调配置，例如：

- `iar/cyt4bb7.eww`
- `iar/project_config/cyt4bb7_cm_7_0.eww`
- `iar/project_config/cyt4bb7_cm_7_1.eww`
- `iar/project_config/cm7_0_cm7_1_debug.xml`

建议分别编译并下载两核程序，再联调运行。

### 3. 外部依赖

项目依赖外部底层库与平台 SDK。仓库中当前未包含完整 `libraries/` 目录，使用前需要按本地开发环境准备对应依赖。

## 当前实现状态

已具备：

- `CYT4BB7` 双核入口与分工
- `CM7_0 / CM7_1` 分离初始化
- 三缓冲共享内存机制
- 串口日志重定向
- 相机采集、图像二值化、目标检测与目标点发布
- 姿态解算、垂向速度估计、高度/姿态/偏航综合混控

当前代码里可以看到的后续方向包括：

- 完善 failsafe / 故障保护
- 扩展更多视觉或定点控制能力
- 完善状态检测与调试日志

## 开发建议

- 多字节跨核共享数据优先使用 `shared_memory`，不要直接依赖裸全局变量
- 日志与业务共享数据分离，避免混用链路
- 如果调整控制参数，优先同时检查 `pilot`、`height`、`zvel_esti` 与电机限幅配置是否匹配
- 如果扩展双核通信，优先沿用当前三缓冲单生产者/单消费者模型

## 相关文档

- [共享内存说明](code/system/shared_memory/README.md)
- [Pilot 控制综合模块](code/algo/pilot/README.md)
- [电机模块说明](code/device/motor/README.md)
- [接收机模块说明](code/system/receiver/README.md)
- [设备管理器说明](code/system/manager/README.md)
