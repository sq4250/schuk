/**
 * waypoint_gen.c — 窗口生成
 *
 * LIT池非空 → window_lit():  TSP序列 → 3点窗口
 * LIT池空   → window_search(): 簇 + fallback轮转
 */
#include "waypoint_gen.h"
#include "core/beacon_state.h"
#include "core/tsp/tsp.h"
#include <string.h>
#include <math.h>
#include <stdio.h>

#define WP_MAX 16
#define PASS_RADIUS   1.00f
#define PASS_RADIUS2  (PASS_RADIUS * PASS_RADIUS)
#define CLUSTER_R2    (300.0f * 300.0f)

/* ── car位置 ── */
static float s_cx, s_cy;       /* 当前 (m) */

/* ── LIT状态 ── */
static waypoint_t s_lit_seq[WP_MAX];
static uint8      s_lit_n;
static uint8      s_lit_prev[BK_MAX];
static bool       s_inited;

/* ── fallback轮转 ── */
static uint8 s_fb_idx;

static bool lit_changed(void) {
    for (uint8 i = 0; i < g_bk.beacon_count && i < BK_MAX; i++)
        if (s_lit_prev[i] != (g_bk.beacons[i].state == BK_ST_LIT ? 1 : 0)) return true;
    return false;
}
static void lit_save(void) {
    for (uint8 i = 0; i < g_bk.beacon_count && i < BK_MAX; i++)
        s_lit_prev[i] = (g_bk.beacons[i].state == BK_ST_LIT) ? 1 : 0;
}
static void lit_collect(void) {
    s_lit_n = 0;
    for (uint8 i = 0; i < g_bk.beacon_count && s_lit_n < WP_MAX; i++) {
        if (g_bk.beacons[i].state == BK_ST_LIT) {
            s_lit_seq[s_lit_n].x = g_bk.beacons[i].world_n;
            s_lit_seq[s_lit_n].y = g_bk.beacons[i].world_w;
            s_lit_n++;
        }
    }
    if (s_lit_n > 1) {
        waypoint_t sorted[WP_MAX];
        tsp_solve((tsp_point_t *)sorted, (const tsp_point_t *)s_lit_seq, s_lit_n, s_cx, s_cy);
        memcpy(s_lit_seq, sorted, s_lit_n * sizeof(waypoint_t));
    }
}

/* ── 位置删点: 车位到达 → 暂时排除该信标(视觉负责加回) ── */
#define PASS_TIMEOUT  2   /* 100ms, 超时后信标可重入窗口 */

static uint8 s_pass_slots[2];    /* 到达信标 slot */
static uint8 s_pass_timers[2];   /* 倒计时 */

static void pass_tick(void) {
    for (uint8 i = 0; i < 2; i++)
        if (s_pass_timers[i] > 0) s_pass_timers[i]--;
}
static bool pass_blocked(uint8 slot) {
    for (uint8 i = 0; i < 2; i++)
        if (s_pass_timers[i] > 0 && s_pass_slots[i] == slot) return true;
    return false;
}
static void pass_mark(uint8 slot) {
    for (uint8 i = 0; i < 2; i++) {
        if (s_pass_timers[i] == 0) { s_pass_slots[i] = slot; s_pass_timers[i] = PASS_TIMEOUT; return; }
    }
    s_pass_slots[0] = slot; s_pass_timers[0] = PASS_TIMEOUT;  /* 覆盖最早的 */
}
static uint8 find_slot(float n, float w) {
    for (uint8 i = 0; i < g_bk.beacon_count && i < BK_MAX; i++) {
        if (fabsf(g_bk.beacons[i].world_n - n) < 0.05f
            && fabsf(g_bk.beacons[i].world_w - w) < 0.05f)
            return g_bk.beacons[i].slot_id;
    }
    return BK_SLOT_NONE;
}

/* ═══════════════════════════════════════════════════════════════
 *  window_lit — LIT巡点: TSP序列 → 3点窗口
 *
 *  删点: 车位接近信标 → 加入 pass 列表, 窗口跳过该信标
 *  加点: beacon_mgr 匹配新灯 → LIT → dispatcher重建序列
 *  重试: pass 超时后信标若仍 LIT → 自然重入窗口
 * ═══════════════════════════════════════════════════════════════ */
static void window_lit(waypoint_t g[3]) {
    if (s_lit_n == 0) return;
    pass_tick();

    /* 位置到达: s_lit_seq[0] 为 TSP 最近信标 */
    {
        float dx = s_cx - s_lit_seq[0].x;
        float dy = s_cy - s_lit_seq[0].y;
        if (dx*dx + dy*dy < PASS_RADIUS2) {
            uint8 slot = find_slot(s_lit_seq[0].x, s_lit_seq[0].y);
            if (slot != BK_SLOT_NONE && !pass_blocked(slot)) {
                pass_mark(slot);
                printf("WP:arrived slot=%u\r\n", slot);
            }
        }
    }

    /* 构建窗口: 跳过 pass_blocked 的信标 */
    uint8 out = 0;
    for (uint8 i = 0; i < s_lit_n && out < 3; i++) {
        uint8 slot = find_slot(s_lit_seq[i].x, s_lit_seq[i].y);
        if (slot != BK_SLOT_NONE && pass_blocked(slot)) continue;
        g[out++] = s_lit_seq[i];
    }
    for (uint8 i = out; i < 3 && i > 0; i--)
        g[i] = g[i-1];
}

/* ═══════════════════════════════════════════════════════════════
 *  window_search — 探索: 簇 → fallback轮转
 * ═══════════════════════════════════════════════════════════════ */
static void window_search(waypoint_t g[3]) {
    uint8 n = (g_bk.beacon_count < BK_MAX) ? g_bk.beacon_count : BK_MAX;

    /* 无信标 → 停在原位, 不输出垃圾坐标 */
    if (n == 0) {
        g[0].x = g[1].x = g[2].x = s_cx;
        g[0].y = g[1].y = g[2].y = s_cy;
        return;
    }

    /* 探索中: 所有可见非LIT信标 → 标记explored */
    for (uint8 i = 0; i < n; i++) {
        if (g_bk.beacons[i].visible && g_bk.beacons[i].state != BK_ST_LIT)
            g_bk.beacons[i].explored = true;
    }

    /* ── 簇搜索: 排除 explored, 找最大簇中心 ── */
    if (n > 0) {
        uint8  best_n = 0; float best_x = 0, best_y = 0;
        for (uint8 i = 0; i < n; i++) {
            if (g_bk.beacons[i].explored) continue;
            float sx = 0, sy = 0; uint8 cn = 0;
            for (uint8 j = 0; j < n; j++) {
                if (g_bk.beacons[j].explored) continue;
                float dx = g_bk.beacons[j].world_n - g_bk.beacons[i].world_n;
                float dy = g_bk.beacons[j].world_w - g_bk.beacons[i].world_w;
                if (dx*dx + dy*dy < CLUSTER_R2) { sx += g_bk.beacons[j].world_n; sy += g_bk.beacons[j].world_w; cn++; }
            }
            if (cn > best_n) { best_n = cn; best_x = sx / (float)cn; best_y = sy / (float)cn; }
        }
        if (best_n > 0) {
            g[0].x = g[1].x = g[2].x = best_x;
            g[0].y = g[1].y = g[2].y = best_y;
            return;
        }
    }

    /* ── fallback轮转: 全已探索, 遍历场地 ── */
    if (n > 0) {
        uint8 k = s_fb_idx % n;
        float dx = s_cx - g_bk.beacons[k].world_n;
        float dy = s_cy - g_bk.beacons[k].world_w;
        if (dx*dx + dy*dy < PASS_RADIUS2) s_fb_idx++;
        k = s_fb_idx % n;
        g[0].x = g[1].x = g[2].x = g_bk.beacons[k].world_n;
        g[0].y = g[1].y = g[2].y = g_bk.beacons[k].world_w;
    }
}

/* ═══════════════════════════════════════════════════════════════
 *  公开API
 * ═══════════════════════════════════════════════════════════════ */

uint8 waypoint_gen_lit_count(void) { return s_lit_n; }

void waypoint_gen_set_car(float wx_cm, float wy_cm) {
    s_cx = wx_cm * 0.01f; s_cy = wy_cm * 0.01f;
}

void waypoint_gen_window(waypoint_t g[3]) {
    static uint32 s_last_stamp;

    if (!s_inited) {
        s_inited = true; s_lit_n = 0;
        memset(s_lit_seq, 0, sizeof(s_lit_seq));
        memset(s_lit_prev, 0, sizeof(s_lit_prev));
        lit_save(); lit_collect();
        s_last_stamp = g_bk.stamp;
    }

    if (g_bk.stamp != s_last_stamp) {
        if (lit_changed() || s_lit_n == 0) {
            lit_save(); lit_collect();
        }
    }
    s_last_stamp = g_bk.stamp;

    if (s_lit_n > 0) { window_lit(g); return; }
    window_search(g);
}
