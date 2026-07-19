/**
 * beacon_waypoint.c — 窗口生成
 *
 * LIT池非空 → window_lit():  TSP序列 → 3点窗口
 * LIT池空   → window_search(): 簇 + fallback轮转
 */
#include "beacon_waypoint.h"
#include "config.h"
#include "beacon_state.h"
#include "core/tsp/tsp.h"
#include <string.h>
#include <math.h>

/* ── 可调参数 ── */
#define WP_MAX                  16
#define PASS_RADIUS_CM          10.0f   /* 到达判定半径 [cm] */
#define VISUAL_ALIGN_DIST_CM    30.0f   /* 切视觉坐标的距离阈值 [cm] */
#define BEACON_CLUSTER_RADIUS   300.0f  /* 簇判定半径 [cm] */
#define VISUAL_FINE_ALIGN       1       /* 1=靠近时目标切视觉坐标 */

/* ── 派生量 ── */
#define PASS_RADIUS     (PASS_RADIUS_CM * 0.01f)
#define PASS_RADIUS2    (PASS_RADIUS * PASS_RADIUS)
#define VISUAL_ALIGN_R2 ((VISUAL_ALIGN_DIST_CM * 0.01f) * (VISUAL_ALIGN_DIST_CM * 0.01f))
#define CLUSTER_R2      ((BEACON_CLUSTER_RADIUS * 0.01f) * (BEACON_CLUSTER_RADIUS * 0.01f))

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
        if (g_bk.beacons[i].state == BK_ST_LIT && !g_bk.beacons[i].hidden) {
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

/* ── 到达检测: 车位距目标 < PASS_RADIUS ── */
static bool car_near(float x, float y) {
    float dx = s_cx - x, dy = s_cy - y;
    return dx*dx + dy*dy < PASS_RADIUS2;
}

static uint8 find_slot(float n, float w) {
    for (uint8 i = 0; i < g_bk.beacon_count && i < BK_MAX; i++) {
        if (fabsf(g_bk.beacons[i].world_n - n) < 0.05f
            && fabsf(g_bk.beacons[i].world_w - w) < 0.05f)
            return g_bk.beacons[i].slot_id;
    }
    return BK_SLOT_NONE;
}

/* ── pass状态: 范围内持续屏蔽, 离开后释放 ── */
static uint8 s_pass_slot = BK_SLOT_NONE;

/* ═══════════════════════════════════════════════════════════════
 *  window_lit — TSP序列 + 位置删点 → 3点窗口
 *
 *  进入pass: car_near(s_lit_seq[0])→hidden+s_pass_slot→lit_collect→删点
 *  pass中:   dispatcher层持续维护hidden, 碰撞检测锁定s_pass_slot
 *  退出pass: 车离开→s_pass_slot=NONE→碰撞检测切回窗口首点→视觉可重添
 * ═══════════════════════════════════════════════════════════════ */
static void window_lit(waypoint_t g[3]) {
    if (s_lit_n == 0) return;

    uint8 i1 = (1 < s_lit_n) ? 1 : s_lit_n - 1;
    uint8 i2 = (2 < s_lit_n) ? 2 : s_lit_n - 1;
    g[0] = s_lit_seq[0]; g[1] = s_lit_seq[i1]; g[2] = s_lit_seq[i2];

#if VISUAL_FINE_ALIGN
    /* 视觉对准: 到达检测 + 目标坐标统一用视觉匹配坐标 (INS抵消) */
    if (s_pass_slot == BK_SLOT_NONE) {
        uint8 slot = find_slot(s_lit_seq[0].x, s_lit_seq[0].y);
        if (slot != BK_SLOT_NONE && !g_bk.beacons[slot].hidden) {
            bool use_vis = g_bk.beacons[slot].in_view;

            /* 到达检测: 视觉坐标优先 (INS漂移抵消), 硬编码兜底 */
            float tx = use_vis ? g_bk.beacons[slot].matched_n : s_lit_seq[0].x;
            float ty = use_vis ? g_bk.beacons[slot].matched_w : s_lit_seq[0].y;
            if (car_near(tx, ty)) {
                s_pass_slot = slot;
                g_bk.beacons[slot].hidden = true;
                lit_save(); lit_collect();
                return;
            }

            /* 精对准: 靠近时目标切视觉坐标 */
            float dx = s_cx - s_lit_seq[0].x, dy = s_cy - s_lit_seq[0].y;
            if (use_vis && dx*dx + dy*dy < VISUAL_ALIGN_R2) {
                g[0].x = g_bk.beacons[slot].matched_n;
                g[0].y = g_bk.beacons[slot].matched_w;
            }
        }
    }
#else
    /* 纯INS过点 */
    if (s_pass_slot == BK_SLOT_NONE && car_near(s_lit_seq[0].x, s_lit_seq[0].y)) {
        uint8 slot = find_slot(s_lit_seq[0].x, s_lit_seq[0].y);
        if (slot != BK_SLOT_NONE && !g_bk.beacons[slot].hidden) {
            s_pass_slot = slot;
            g_bk.beacons[slot].hidden = true;
            lit_save(); lit_collect();
        }
    }
#endif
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
        if (car_near(g_bk.beacons[k].world_n, g_bk.beacons[k].world_w))
            s_fb_idx++;
        k = s_fb_idx % n;
        g[0].x = g[1].x = g[2].x = g_bk.beacons[k].world_n;
        g[0].y = g[1].y = g[2].y = g_bk.beacons[k].world_w;
    }
}

/* ═══════════════════════════════════════════════════════════════
 *  公开API
 * ═══════════════════════════════════════════════════════════════ */

uint8 waypoint_gen_lit_count(void) { return s_lit_n; }

uint8 waypoint_gen_pass_slot(void) { return s_pass_slot; }

bool waypoint_gen_nearest_lit(float *n, float *w) {
    if (s_lit_n == 0) { *n = 0; *w = 0; return false; }
    *n = s_lit_seq[0].x; *w = s_lit_seq[0].y;
    return true;
}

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

    /* pass状态维护: 在dispatcher之前, 防bearing清hidden后误重建 */
    if (s_pass_slot != BK_SLOT_NONE) {
        if (car_near(g_bk.beacons[s_pass_slot].world_n,
                     g_bk.beacons[s_pass_slot].world_w)) {
            g_bk.beacons[s_pass_slot].hidden = true;  /* 持续屏蔽 */
        } else {
            s_pass_slot = BK_SLOT_NONE;
        }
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
