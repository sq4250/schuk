#include "waypoint_gen.h"
#include "core/tsp/tsp.h"
#include "core/car_utils/car_utils.h"
#include "hal/ipc_beacon/ipc_beacon.h"
#include "config.h"
#include <string.h>
#include <stdio.h>

/* ═══════════════════════════════════════════════════════════════
 *  waypoint_gen — 视觉唯一真相源
 *
 *  序列维护规则:
 *    1. 只通过图像匹配更新 — vst 穿过仅滑窗, 不消费航点
 *    2. 视野内更新 LIT/UNVISITED, 视野外保持原状态 (beacon_mgr 保证)
 *    3. LIT 集合变更 → 全量重建序列 → TSP 排序
 *    4. 序列全空 → 搜索模式 (search_pos)
 *    5. 不足 3 个 → 重复最后一个
 * ═══════════════════════════════════════════════════════════════ */

/* ── 已知亮灯序列 (仅由视觉维护) ── */
static waypoint_t s_seq[CAR_MAX_WAYPOINTS];
static uint8      s_seq_slots[CAR_MAX_WAYPOINTS];
static uint8      s_seq_count;

/* ── 滑动窗口 ── */
static uint8 s_window_idx;

/* ── 变更检测 ── */
static uint32 s_ipc_ts;
static uint8  s_lit_prev[IPC_BEACON_MAX];  /* 上一帧各信标 LIT 快照: 1=LIT, 0=other */

/* ── 搜索模式 ── */
static bool s_in_search;  /* true = 当前序列来自 search_pos, 不是真实灯 */

/* ═══════════════════════════════════════════════════════════════
 *  LIT 集合变更检测
 * ═══════════════════════════════════════════════════════════════ */

static bool lit_set_changed(const ipc_beacon_t *ipc) {
    for (uint8 i = 0; i < ipc->beacon_count && i < IPC_BEACON_MAX; i++) {
        uint8 cur = (ipc->beacons[i].state == BK_STATE_LIT) ? 1 : 0;
        if (s_lit_prev[i] != cur) return true;
    }
    return false;
}

static void lit_snapshot_save(const ipc_beacon_t *ipc) {
    memset(s_lit_prev, 0, sizeof(s_lit_prev));
    for (uint8 i = 0; i < ipc->beacon_count && i < IPC_BEACON_MAX; i++) {
        s_lit_prev[i] = (ipc->beacons[i].state == BK_STATE_LIT) ? 1 : 0;
    }
}

/* ═══════════════════════════════════════════════════════════════
 *  序列重建: 从 IPC 全量收集 LIT 信标 → TSP 排序
 * ═══════════════════════════════════════════════════════════════ */

static void seq_rebuild(const ipc_beacon_t *ipc) {
    s_seq_count = 0;
    s_in_search = false;

    /* 收集所有 state==LIT 的信标 (不管 in_view) */
    for (uint8 i = 0; i < ipc->beacon_count && s_seq_count < CAR_MAX_WAYPOINTS; i++) {
        const ipc_beacon_entry_t *b = &ipc->beacons[i];
        if (b->state == BK_STATE_LIT) {
            s_seq[s_seq_count].x = b->world_n;
            s_seq[s_seq_count].y = b->world_w;
            s_seq_slots[s_seq_count] = b->slot_id;
            s_seq_count++;
        }
    }

    if (s_seq_count == 0) {
        /* 无已知亮灯 → 搜索模式 */
        if (ipc->search_valid
            && fabsf(ipc->search_world_n) < 1e6f
            && fabsf(ipc->search_world_w) < 1e6f) {
            s_seq[0].x = ipc->search_world_n;
            s_seq[0].y = ipc->search_world_w;
            s_seq_slots[0] = WP_SEARCH_SLOT_ID;
            s_seq_count = 1;
            s_in_search = true;
        }
        /* 如果 search 也无效 → s_seq_count 保持 0, 外部做最后兜底外推 */
    }

    /* TSP 排序 (从车当前位置出发) */
    if (s_seq_count > 1 && !s_in_search) {
        waypoint_t unordered[CAR_MAX_WAYPOINTS];
        uint8     slot_copy[CAR_MAX_WAYPOINTS];
        for (uint8 i = 0; i < s_seq_count; i++) {
            unordered[i] = s_seq[i];
            slot_copy[i] = s_seq_slots[i];
        }

        waypoint_t ordered[CAR_MAX_WAYPOINTS];
        tsp_solve(ordered, unordered, s_seq_count, ipc->car_world_n, ipc->car_world_w);

        /* 映射回 slot_id */
        for (uint8 i = 0; i < s_seq_count; i++) {
            bool found = false;
            for (uint8 j = 0; j < s_seq_count; j++) {
                if (fabsf(unordered[j].x - ordered[i].x) < 0.01f
                    && fabsf(unordered[j].y - ordered[i].y) < 0.01f) {
                    s_seq[i]       = ordered[i];
                    s_seq_slots[i] = slot_copy[j];
                    found = true;
                    break;
                }
            }
            if (!found) {
                s_seq[i]       = ordered[i];
                s_seq_slots[i] = 255;
            }
        }
    }

    /* 窗口重置 */
    s_window_idx = 0;
}

/* ═══════════════════════════════════════════════════════════════
 *  公开 API
 * ═══════════════════════════════════════════════════════════════ */

void waypoint_gen_get_window(waypoint_t g[3]) {
    ipc_beacon_t ipc;
    bool ipc_new = ipc_beacon_read(&ipc, &s_ipc_ts);

    /* 静态度初始化 */
    static bool s_first = true;
    if (s_first) {
        s_first = false;
        memset(s_seq, 0, sizeof(s_seq));
        memset(s_seq_slots, 0, sizeof(s_seq_slots));
        memset(s_lit_prev, 0, sizeof(s_lit_prev));
        s_seq_count  = 0;
        s_window_idx = 0;
        s_in_search  = false;
        s_ipc_ts     = 0;

        if (ipc.beacon_count > 0) {
            lit_snapshot_save(&ipc);
            seq_rebuild(&ipc);
        }
    }

    /* ── LIT 集合变更 → 全量重建序列 ── */
    if (ipc_new && lit_set_changed(&ipc)) {
        lit_snapshot_save(&ipc);
        seq_rebuild(&ipc);
        printf("WP:rebuild LIT set changed count=%u search=%u\r\n",
               s_seq_count, (unsigned)s_in_search);
    }

    /* ── 搜索模式下出现新灯 → 重建已在上面处理 ── */

    /* ── 窗口滑过头 (全部航点都穿过了但 LIT 集合没变) → 回到第一个 ── */
    if (s_window_idx >= s_seq_count && s_seq_count > 0) {
        s_window_idx = 0;
    }

    /* ── 输出 3 窗口 ── */
    if (s_seq_count == 0) {
        /* 最后兜底: 车前方外推 3 个点 (无信标、无 search_pos) */
        g[0].x = ipc.car_world_n + 1.0f;  g[0].y = ipc.car_world_w;
        g[1].x = ipc.car_world_n + 2.0f;  g[1].y = ipc.car_world_w;
        g[2].x = ipc.car_world_n + 3.0f;  g[2].y = ipc.car_world_w;
        return;
    }

    /* 凑数: 不足 3 个 → 重复最后一个 */
    uint8 i0 = s_window_idx;
    uint8 i1 = (i0 + 1 < s_seq_count) ? i0 + 1 : s_seq_count - 1;
    uint8 i2 = (i0 + 2 < s_seq_count) ? i0 + 2 : s_seq_count - 1;
    g[0] = s_seq[i0];
    g[1] = s_seq[i1];
    g[2] = s_seq[i2];
}

void waypoint_gen_check_hit(const vst_state_t *prev, const vst_state_t *next) {
    if (s_seq_count == 0 || s_window_idx >= s_seq_count) return;

    const waypoint_t *tgt = &s_seq[s_window_idx];

    if (!car_check_hit(prev->x, prev->y, next->x, next->y,
                       tgt->x, tgt->y, CAR_TOL_XY)) return;

    /* vst 穿过 → 只滑窗, 不动序列 */
    s_window_idx++;
    printf("WP:window advance idx=%u/%u slot=%u\r\n",
           s_window_idx, s_seq_count, s_seq_slots[s_window_idx - 1]);
}
