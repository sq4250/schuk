#pragma once

#include "core/car_state.h"
#include "hal/ipc_beacon/ipc_beacon.h"
#include "zf_common_typedef.h"

/* ═══════════════════════════════════════════════════════════════
 *  waypoint_gen — 视觉唯一真相源 → 3 航点窗口
 *
 *  序列规则:
 *    - 只通过图像匹配更新 LIT/UNVISITED (beacon_mgr 保证)
 *    - 视野内更新状态, 视野外保持
 *    - LIT 集合变更 → 全量重建 → TSP 排序
 *    - vst 穿过只滑窗, 不消费航点
 *    - 序列全空 → 搜索模式
 *    - 不足 3 个 → 重复最后一个
 *
 *  输入: IPC 信标状态 (M7_0 → M7_1)
 *  输出: 3 个有序 world 航点 (m, NWU), 直接喂 NN
 * ═══════════════════════════════════════════════════════════════ */

/* ── 搜索点特殊 slot_id ── */
#define WP_SEARCH_SLOT_ID  254

/* ── API (20Hz, car_master 调用) ── */

/* 每帧获取当前 3 航点窗口 */
void waypoint_gen_get_window(waypoint_t g[3]);

/* vst 推进后调用: 检测是否穿过当前 g1, 只滑窗 */
void waypoint_gen_check_hit(const vst_state_t *prev, const vst_state_t *next);
