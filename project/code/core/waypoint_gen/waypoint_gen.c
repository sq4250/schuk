#include "waypoint_gen.h"
#include "core/tsp/tsp.h"
#include "core/car_utils/car_utils.h"
#include "hal/ipc_beacon/ipc_beacon.h"
#include "config.h"
#include <string.h>
#include <math.h>
#include <stdio.h>
/* car_clamp 是 car_utils.h 中定义的宏, car_check_hit 和 car_wrap_pi 是其中声明的函数.
   不要在这里重复 extern 声明 — 包含 car_utils.h 即可. */

/* ═══════════════════════════════════════════════════════════════
 *  池条目
 * ═══════════════════════════════════════════════════════════════ */

typedef struct {
    waypoint_t wp;               /* world 坐标 (m) */
    uint8      slot_id;          /* 信标号 / SEARCH_SLOT_ID / 255(外推) */
    bool       is_explore;       /* true=穿过即移除 */
} pool_entry_t;

/* ═══════════════════════════════════════════════════════════════
 *  静态状态
 * ═══════════════════════════════════════════════════════════════ */

/* ⚠️  BSS 零化假设: 这些静态变量依赖编译器的 BSS 零初始化.
 *    如果 BSS 未清零 (如掉电重启但有部分保留), 首帧 s_first 守卫会重初始化.
 *    不要在声明时赋非零初值 — C 标准下静态存储期变量零初始化是保证的. */

static pool_entry_t s_pool[WP_POOL_MAX];
static uint8        s_pool_count;

static waypoint_t s_ordered[WP_POOL_MAX];
static uint8      s_ordered_slots[WP_POOL_MAX];
static uint8      s_ordered_count;

static uint8 s_window_idx;

/* ⚠️  IPC timestamp 追踪: 初始为 0, IPC 从 1 开始递增.
 *    如果 IPC 的 timestamp 也从 0 开始, 第一帧会被读为 "无更新".
 *    ipc_beacon_init() 和 ipc_beacon_publish() 都需要 timestamp++ 后写入. */
static uint32 s_ipc_timestamp;
static uint8  s_lit_snapshot[IPC_BEACON_MAX];

/* ⚠️  确认延时: 20Hz tick 计数.
 *    WP_CONFIRM_MS / 50 = tick 数, 余数会被截断.
 *    例如 500ms → 10 ticks = 500ms 精确.
 *    非 50 整数倍的延时会有误差 (如 300ms → 6 ticks = 300ms 精确).
 *    不要设小于 50ms 的延时 (会被截为 0, 立即触发). */
static bool   s_confirm_pending;
static uint8  s_confirm_slot;
static uint16 s_confirm_ticks;

/* ═══════════════════════════════════════════════════════════════
 *  辅助
 * ═══════════════════════════════════════════════════════════════ */

static float dist2(float x1, float y1, float x2, float y2) {
    float dx = x1 - x2, dy = y1 - y2;
    return dx * dx + dy * dy;
}

/* ═══════════════════════════════════════════════════════════════
 *  池构建
 * ═══════════════════════════════════════════════════════════════ */

static void pool_build(const ipc_beacon_t *ipc, float car_n, float car_w, float car_theta) {
    s_pool_count = 0;

    /* ① 活跃信标 */
    for (uint8 i = 0; i < ipc->beacon_count && s_pool_count < WP_POOL_MAX; i++) {
        const ipc_beacon_entry_t *b = &ipc->beacons[i];
        if (b->state == BK_STATE_LIT) {
            pool_entry_t *e = &s_pool[s_pool_count++];
            e->wp.x       = b->world_n;
            e->wp.y       = b->world_w;
            e->slot_id    = b->slot_id;
            e->is_explore = false;
        }
    }

    /* ② 搜索位置 (避免与已有信标重合) */
    if (ipc->search_valid && s_pool_count < WP_POOL_MAX
        && fabsf(ipc->search_world_n) < 1e6f && fabsf(ipc->search_world_w) < 1e6f) {
        bool dup = false;
        for (uint8 i = 0; i < s_pool_count; i++) {
            if (dist2(s_pool[i].wp.x, s_pool[i].wp.y,
                      ipc->search_world_n, ipc->search_world_w) < 0.01f) {
                dup = true; break;
            }
        }
        if (!dup) {
            pool_entry_t *e = &s_pool[s_pool_count++];
            e->wp.x       = ipc->search_world_n;
            e->wp.y       = ipc->search_world_w;
            e->slot_id    = WP_SEARCH_SLOT_ID;
            e->is_explore = true;
        }
    }

    /* ③ 外推填充至 ≥3 */
    while (s_pool_count < 3 && s_pool_count < WP_POOL_MAX) {
        pool_entry_t *e = &s_pool[s_pool_count];
        e->is_explore = true;
        e->slot_id    = 255;

        if (s_pool_count == 0) {
            /* 0个: 沿飞机前方 */
            e->wp.x = car_n + cosf(car_theta) * WP_EXTRAPOLATE_DIST;
            e->wp.y = car_w + sinf(car_theta) * WP_EXTRAPOLATE_DIST;
        } else if (s_pool_count == 1) {
            /* 1个: 沿 car → pool[0] 方向继续 */
            float dx = s_pool[0].wp.x - car_n;
            float dy = s_pool[0].wp.y - car_w;
            float len = sqrtf(dx*dx + dy*dy);
            if (len < 0.01f) { dx = cosf(car_theta); dy = sinf(car_theta); len = 1.0f; }
            e->wp.x = s_pool[0].wp.x + dx / len * WP_EXTRAPOLATE_DIST;
            e->wp.y = s_pool[0].wp.y + dy / len * WP_EXTRAPOLATE_DIST;
        } else {
            /* 2+: 沿最后两点连线方向 */
            int i1 = (int)s_pool_count - 2;
            int i2 = (int)s_pool_count - 1;
            float dx = s_pool[i2].wp.x - s_pool[i1].wp.x;
            float dy = s_pool[i2].wp.y - s_pool[i1].wp.y;
            float len = sqrtf(dx*dx + dy*dy);
            if (len < 0.01f) { dx = cosf(car_theta); dy = sinf(car_theta); len = 1.0f; }
            e->wp.x = s_pool[i2].wp.x + dx / len * WP_EXTRAPOLATE_DIST;
            e->wp.y = s_pool[i2].wp.y + dy / len * WP_EXTRAPOLATE_DIST;
        }
        s_pool_count++;
    }
}

/* ═══════════════════════════════════════════════════════════════
 *  LIT 快照变更检测
 * ═══════════════════════════════════════════════════════════════ */

static bool lit_state_changed(const ipc_beacon_t *ipc) {
    for (uint8 i = 0; i < ipc->beacon_count && i < IPC_BEACON_MAX; i++) {
        uint8 cur = (ipc->beacons[i].state == BK_STATE_LIT) ? 1 : 0;
        if (s_lit_snapshot[i] != cur) return true;
    }
    return false;
}

static void lit_snapshot_save(const ipc_beacon_t *ipc) {
    memset(s_lit_snapshot, 0, sizeof(s_lit_snapshot));
    for (uint8 i = 0; i < ipc->beacon_count && i < IPC_BEACON_MAX; i++) {
        s_lit_snapshot[i] = (ipc->beacons[i].state == BK_STATE_LIT) ? 1 : 0;
    }
}

/* ═══════════════════════════════════════════════════════════════
 *  TSP 排序 → ordered 数组, 重置窗口
 * ═══════════════════════════════════════════════════════════════ */

static void tsp_reorder(float car_n, float car_w) {
    if (s_pool_count == 0) {
        s_ordered_count = 0;
        s_window_idx    = 0;
        return;
    }

    /* 准备无序坐标 */
    waypoint_t unordered[WP_POOL_MAX];
    for (uint8 i = 0; i < s_pool_count; i++)
        unordered[i] = s_pool[i].wp;

    /* TSP 排序 */
    waypoint_t ordered[WP_POOL_MAX];
    tsp_solve(ordered, unordered, s_pool_count, car_n, car_w);

    /* 保存有序结果 + slot_id 映射 */
    s_ordered_count = s_pool_count;
    for (uint8 i = 0; i < s_pool_count; i++) {
        /* ⚠️  TSP 只重排坐标, slot_id 需要从 pool 按坐标反查.
         *    如果 pool 中有两个点坐标完全重合 (去重失败),
         *    这里可能把 slot_id 映射错误.
         *    去重依赖 pool_build() 中 search_pos 和已有信标的 1cm 去重门槛. */
        bool found = false;
        for (uint8 j = 0; j < s_pool_count; j++) {
            if (fabsf(s_pool[j].wp.x - ordered[i].x) < 0.001f
                && fabsf(s_pool[j].wp.y - ordered[i].y) < 0.001f) {
                s_ordered[i]       = ordered[i];
                s_ordered_slots[i] = s_pool[j].slot_id;
                found = true;
                break;
            }
        }
        if (!found) {
            s_ordered[i]       = ordered[i];
            s_ordered_slots[i] = 255;  /* fallback */
        }
    }

    /* 窗口从 0 开始 (如果旧窗口指向的点在重排后偏移了, 重置)
       ⚠️  TSP 重排后窗口重置为 0:
       - 好处: 新顺序立即生效, TSP 的第一个点就是当前位置应该去的最优目标
       - 风险: 如果车已接近旧序列的 g2, 重排后可能回头飞向新序列的 g1'
         但 TSP 贪心保证从 car_pos 出发 — 如果车已远离旧 g1, 新 g1' 不会是那个点
       - 实际: TSP 从车当前位置 start, 所以已经经过的点自然不在最前面 */
    s_window_idx = 0;
}

/* ═══════════════════════════════════════════════════════════════
 *  公开 API
 * ═══════════════════════════════════════════════════════════════ */

void waypoint_gen_get_window(waypoint_t g[3]) {
    /* ── 读 IPC ── */
    ipc_beacon_t ipc;
    bool ipc_new = ipc_beacon_read(&ipc, &s_ipc_timestamp);

    /* 静态度初始化 */
    static bool s_first = true;
    if (s_first) {
        s_first = false;
        memset(&s_pool, 0, sizeof(s_pool));
        memset(s_ordered, 0, sizeof(s_ordered));
        memset(s_ordered_slots, 0, sizeof(s_ordered_slots));
        s_pool_count    = 0;
        s_ordered_count = 0;
        s_window_idx    = 0;
        s_confirm_pending = false;
        s_ipc_timestamp   = 0;

        if (ipc.beacon_count > 0) {
            pool_build(&ipc, ipc.car_world_n, ipc.car_world_w, 0.0f);
            lit_snapshot_save(&ipc);
            tsp_reorder(ipc.car_world_n, ipc.car_world_w);
        }
    }

    /* ── 确认延时到期 ── */
    /* ⚠️  每次只处理一个待确认信标.
     *    如果在确认期间又穿过了另一个目标点, 会覆盖前一个待确认项.
     *    (check_hit 中写入 s_confirm_slot 和 s_confirm_ticks).
     *    这不会导致逻辑错误 — 前一个目标要么灯已灭 (已在 pool 之外),
     *    要么灯没灭 (pool 中保留, 下次 TSP 自然覆盖). */
    if (s_confirm_pending) {
        if (--s_confirm_ticks == 0) {
            s_confirm_pending = false;

            /* 拉最新 IPC */
            ipc_beacon_t cfm_ipc;
            uint32 dummy = s_ipc_timestamp;
            ipc_beacon_read(&cfm_ipc, &dummy);

            /* 检查目标是否已灭 */
            bool gone = true;
            for (uint8 i = 0; i < cfm_ipc.beacon_count; i++) {
                if (cfm_ipc.beacons[i].slot_id == s_confirm_slot
                    && cfm_ipc.beacons[i].state == BK_STATE_LIT) {
                    gone = false; break;
                }
            }
            if (gone) {
                pool_build(&cfm_ipc, cfm_ipc.car_world_n, cfm_ipc.car_world_w, 0.0f);
                lit_snapshot_save(&cfm_ipc);
                tsp_reorder(cfm_ipc.car_world_n, cfm_ipc.car_world_w);
                printf("WP:confirm slot%u gone → TSP\r\n", s_confirm_slot);
            }
            /* 灯没灭: pool 不变, 车已前进, 下次 TSP 由事件触发 */
        }
    }

    /* ── 信标 LIT 状态变更 → 重建 ── */
    if (ipc_new && lit_state_changed(&ipc)) {
        pool_build(&ipc, ipc.car_world_n, ipc.car_world_w, 0.0f);
        lit_snapshot_save(&ipc);
        tsp_reorder(ipc.car_world_n, ipc.car_world_w);
        s_confirm_pending = false;
        printf("WP:TSP lit change pool=%u\r\n", s_pool_count);
    }

    /* ── 窗口耗尽 → 补点重排 ── */
    if (s_ordered_count == 0 || s_window_idx >= s_ordered_count) {
        if (s_pool_count > 0) {
            pool_build(&ipc, ipc.car_world_n, ipc.car_world_w, 0.0f);
            tsp_reorder(ipc.car_world_n, ipc.car_world_w);
            printf("WP:TSP replenish pool=%u\r\n", s_pool_count);
        }
    }

    /* ── 输出 3 窗口 ── */
    if (s_ordered_count == 0) {
        /* ⚠️  完全没有航点 (IPC 无 LIT 信标, 无 search_pos, 外推也失败).
         *    不应该发生 — pool_build 保证最少 3 个外推点.
         *    如果到了这里, 说明 pool_build 有 bug 或 WP_POOL_MAX 配置过小. */
        g[0].x = ipc.car_world_n + 1.0f;  g[0].y = ipc.car_world_w;
        g[1].x = ipc.car_world_n + 2.0f;  g[1].y = ipc.car_world_w;
        g[2].x = ipc.car_world_n + 3.0f;  g[2].y = ipc.car_world_w;
        return;
    }

    uint8 i0 = s_window_idx;
    uint8 i1 = (i0 + 1 < s_ordered_count) ? i0 + 1 : s_ordered_count - 1;
    uint8 i2 = (i0 + 2 < s_ordered_count) ? i0 + 2 : s_ordered_count - 1;
    g[0] = s_ordered[i0];
    g[1] = s_ordered[i1];
    g[2] = s_ordered[i2];
}

void waypoint_gen_check_hit(const vst_state_t *prev, const vst_state_t *next) {
    if (s_ordered_count == 0 || s_window_idx >= s_ordered_count) return;

    const waypoint_t *tgt = &s_ordered[s_window_idx];
    uint8 slot = s_ordered_slots[s_window_idx];

    if (!car_check_hit(prev->x, prev->y, next->x, next->y,
                       tgt->x, tgt->y, CAR_TOL_XY)) return;

    /* ── 命中! 推进窗口 ── */
    s_window_idx++;
    printf("WP:hit slot=%u idx=%u/%u\r\n", slot, s_window_idx, s_ordered_count);

    if (slot == WP_SEARCH_SLOT_ID || slot == 255) {
        /* 探索点/外推点: 从池中移除 + 立即 TSP */
        for (uint8 i = 0; i < s_pool_count; i++) {
            if (s_pool[i].slot_id == slot) {
                for (uint8 j = i; j < s_pool_count - 1; j++)
                    s_pool[j] = s_pool[j + 1];
                s_pool_count--;
                break;
            }
        }
        tsp_reorder(next->x, next->y);
        s_confirm_pending = false;
        printf("WP:explore removed → TSP pool=%u\r\n", s_pool_count);
    } else {
        /* 目标点: 窗口已推进, 启动确认延时 */
        s_confirm_pending = true;
        s_confirm_slot    = slot;
        s_confirm_ticks   = WP_CONFIRM_MS / 50;  /* ms → 20Hz tick */
        printf("WP:target confirm slot=%u %ums\r\n", slot, (unsigned)WP_CONFIRM_MS);
    }
}
