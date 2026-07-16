#pragma once

#include "core/car_state.h"
#include "hal/ipc_beacon/ipc_beacon.h"
#include "zf_common_typedef.h"

/* ═══════════════════════════════════════════════════════════════
 *  waypoint_gen — 信标状态 → 3 航点窗口
 *
 *  输入: IPC 信标状态 (M7_0 → M7_1)
 *  输出: 3 个有序 world 航点 (m, NWU), 直接喂 NN
 *
 *  内部:
 *    - 统一池: 活跃信标 + 搜索位置 + 外推填充
 *    - TSP 最近邻排序 (从车当前位置出发)
 *    - 滑动窗口 (3+1), 自管理到达检测
 *    - 目标点到达确认延时 (等视觉反馈)
 *    - 探索点穿过即移除 (不依赖视觉)
 * ═══════════════════════════════════════════════════════════════ */

/* ── API (20Hz, car_master 调用) ── */

/* 每帧更新: 消费 IPC + 推进内部状态机, 输出当前 3 航点
   应在 vst 推进前调用, 获取最新的窗口 */
void waypoint_gen_get_window(waypoint_t g[3]);

/* vst 推进后调用: 检测是否穿过当前 g1 航点
   内部完成窗口推进 + 确认延时逻辑 */
void waypoint_gen_check_hit(const vst_state_t *prev, const vst_state_t *next);
