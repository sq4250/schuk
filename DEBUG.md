# feat/waypoint-gen 调试指南

## 架构

```
M7_0 (50Hz)                            M7_1 (20Hz)
beacon_mgr + car_get()                 car_master_update()
    │                                       │
ipc_beacon_publish()                   waypoint_gen_get_window()
    │ seqlock + cache mgmt                  │ pool_build + TSP
    └──────── shared memory ─────────→      │ 3-window → NN → car
```

## 启动顺序

1. M7_0 `tasks_init()` → UART2 初始化 + `ipc_beacon_init()`
2. M7_1 `main()` → `ipc_beacon_init()` → `pit_ms_init(PIT_CH10, 50)`
3. M7_1 等 2s 延迟 → 首帧 IPC 到达 → `car_master_update()` 开始

**如果 UART2 在 CM7_1 首次 TX 时未就绪 → 无输出。检查 CM7_0 先启动。**

## 关键 printf 关键字

| 前缀 | 含义 | 预期频率 |
|------|------|---------|
| `WP:TSP lit` | 信标 LIT 状态变化触发 TSP | 事件驱动 |
| `WP:TSP replenish` | 窗口耗尽补点 | 罕见 |
| `WP:TSP confirm` | 目标确认延时到期, 信标已灭 | 到达后 500ms |
| `WP:hit target` | vst 穿过目标点 | 每次到达 |
| `WP:hit explore` | vst 穿过探索点 | 每次到达 |
| `T\|vst=` | 周期状态 (每 500ms) | 2Hz |

## 常见问题

### 车不动 / 收不到指令
```
→ 检查 UART2 物理连接
→ 检查 M7_0 tasks_init 是否调了 uart_init_ch(UART_CH_CAR...)
→ 检查 car_send_cmd_action 被调用 (在 car_master_update 中)
→ 检查小车端 refactor/pure-executor 分支 CMD 0x10 解析
```

### waypoint_gen 始终输出外推点
```
→ IPC 是否正常工作? (printf beacon_count)
→ beacon_mgr 是否匹配到 LIT? (检查 s_bk[k].state)
→ 摄像头收到图像? (检查 UART3/5 image board)
```

### TSP 频繁重排 / 航点跳动
```
→ 信标 LIT 状态是否频繁抖动? (检查 beacon_mgr matched 稳定性)
→ BEACON_MATCH_GATE 是否过小?
→ pool 中搜索位置是否漂移?
```

### vst 偏差大 / NN 动作异常
```
→ vst 从 (0,0,0,0,0) 开始, 与真实车位姿不对齐
→ 短期方案: 用 IPC car_world_n/w 初始化 vst.x/y
→ 长期方案: 车回传全状态 x,y,θ,v,δ
```

## 单位速查

| 位置 | 单位 |
|------|------|
| beacon_mgr 内部 | cm |
| IPC ipc_beacon | **m** (SI) |
| NN 输入 8D | **m, m/s, rad** (SI) |
| NN 输出 a | **m/s²** |
| CMD 0x10 线协议 a | **cm/s²** (车端 ÷100) |
| CMD 0x10 线协议 omega | **rad/s** |
| CMD 0x20 线协议 x,y | **cm** |
| config.h 所有 CAR_/WP_ 宏 | **SI** |

## 文件速查

| 模块 | 文件 | 核 |
|------|------|:---:|
| IPC 定义 | `hal/ipc_beacon/ipc_beacon.h` | 双核 |
| IPC 实现 | `hal/ipc_beacon/ipc_beacon.c` | 双核 |
| IPC 写入 | `app/tasks/tasks.c → ipc_beacon_publish()` | M7_0 |
| 航点生成 | `core/waypoint_gen/waypoint_gen.c` | M7_1 |
| NN 推理 | `core/nn_inference/nn_inference.c` | M7_1 |
| 运动学 | `core/kinematics/kinematics.c` | M7_1 |
| 规划主循环 | `app/car_master/car_master.c` | M7_1 |
| M7_1 入口 | `user/main_cm7_1.c` | M7_1 |
| M7_1 ISR | `user/cm7_1_isr.c` | M7_1 |
| 参数 | `config.h` (CAR_* / WP_* 段) | 双核 |
