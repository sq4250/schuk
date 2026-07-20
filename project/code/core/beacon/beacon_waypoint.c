/**
 * beacon_waypoint.c — 窗口生成
 *
 * LIT池非空 → window_lit():  TSP序列 → 3点窗口 + 过点判断 (visited_last 单slot)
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
#define BEACON_CLUSTER_RADIUS   300.0f  /* 簇判定半径 [cm] */

/* ── 派生量 ── */
#define PASS_RADIUS     (PASS_RADIUS_CM * 0.01f)
#define PASS_RADIUS2    (PASS_RADIUS * PASS_RADIUS)
#define CLUSTER_R2      ((BEACON_CLUSTER_RADIUS * 0.01f) * (BEACON_CLUSTER_RADIUS * 0.01f))

/* ── car位置 ── */
static float s_cx, s_cy;       /* 当前 (m) */

/* ── LIT状态 ── */
static waypoint_t s_lit_seq[WP_MAX];
static uint8      s_lit_n;

/* ── visited_last: 过点屏蔽, 单slot, 下次过点覆盖 ── */
static waypoint_t s_visited_last;
static bool       s_visited_last_valid;

/* ── fallback轮转 ── */
static uint8 s_fb_idx;

static bool car_near(float x, float y) {
    float dx = s_cx - x, dy = s_cy - y;
    return dx*dx + dy*dy < PASS_RADIUS2;
}

static void lit_collect(void) {
    s_lit_n = 0;
    for (uint8 i = 0; i < g_bk.beacon_count && s_lit_n < WP_MAX; i++) {
        if (g_bk.beacons[i].state == BK_ST_LIT) {
            /* 跳过 visited_last, 防立即重入 */
            if (s_visited_last_valid) {
                float dx = g_bk.beacons[i].world_n - s_visited_last.x;
                float dy = g_bk.beacons[i].world_w - s_visited_last.y;
                if (dx*dx + dy*dy < PASS_RADIUS2) continue;
            }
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

/* ═══════════════════════════════════════════════════════════════
 *  window_lit — TSP序列 → 3点窗口
 * ═══════════════════════════════════════════════════════════════ */
static void window_lit(waypoint_t g[3]) {
    if (s_lit_n == 0) return;

    uint8 i1 = (1 < s_lit_n) ? 1 : s_lit_n - 1;
    uint8 i2 = (2 < s_lit_n) ? 2 : s_lit_n - 1;
    g[0] = s_lit_seq[0]; g[1] = s_lit_seq[i1]; g[2] = s_lit_seq[i2];
}

/* ═══════════════════════════════════════════════════════════════
 *  window_search — 探索: 簇 → fallback轮转
 * ═══════════════════════════════════════════════════════════════ */
static void window_search(waypoint_t g[3]) {
    uint8 n = (g_bk.beacon_count < BK_MAX) ? g_bk.beacon_count : BK_MAX;

    if (n == 0) {
        g[0].x = g[1].x = g[2].x = s_cx;
        g[0].y = g[1].y = g[2].y = s_cy;
        return;
    }

    /* 标记 explored: 可见非LIT → explored. visited_last 也标记, 防回环. */
    for (uint8 i = 0; i < n; i++) {
        if (g_bk.beacons[i].visible && g_bk.beacons[i].state != BK_ST_LIT)
            g_bk.beacons[i].explored = true;
        if (s_visited_last_valid) {
            float dx = g_bk.beacons[i].world_n - s_visited_last.x;
            float dy = g_bk.beacons[i].world_w - s_visited_last.y;
            if (dx*dx + dy*dy < PASS_RADIUS2)
                g_bk.beacons[i].explored = true;
        }
    }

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

bool waypoint_gen_nearest_lit(float *n, float *w) {
    if (s_lit_n == 0) { *n = 0; *w = 0; return false; }
    *n = s_lit_seq[0].x; *w = s_lit_seq[0].y;
    return true;
}

void waypoint_gen_set_car(float wx_cm, float wy_cm) {
    s_cx = wx_cm * 0.01f; s_cy = wy_cm * 0.01f;
}

/* ── 无条件调试打印: 匹配结果 + 可见信标世界坐标 ── */
void waypoint_gen_debug(void) {
    printf("BK[%u]:", (unsigned)g_bk.stamp & 0xFFFF);
    for (uint8 i = 0; i < g_bk.beacon_count && i < BK_MAX; i++) {
        if (g_bk.beacons[i].state == BK_ST_LIT) {
            float dn = g_bk.beacons[i].matched_n - g_bk.beacons[i].world_n;
            float dw = g_bk.beacons[i].matched_w - g_bk.beacons[i].world_w;
            float dist = sqrtf(dn*dn + dw*dw);
            printf(" #%u HW(%.0f,%.0f)<-C(%.0f,%.0f)d=%.0fcm",
                   i, (double)g_bk.beacons[i].world_n, (double)g_bk.beacons[i].world_w,
                   (double)g_bk.beacons[i].matched_n, (double)g_bk.beacons[i].matched_w,
                   (double)(dist * 100.0f));
        } else if (g_bk.beacons[i].visible) {
            printf(" #%u HW(%.0f,%.0f)[vis]",
                   i, (double)g_bk.beacons[i].world_n, (double)g_bk.beacons[i].world_w);
        }
    }
    printf("\r\n");
}

void waypoint_gen_window(waypoint_t g[3]) {
    static uint32 s_last_stamp;

    if (g_bk.stamp != s_last_stamp) {
        lit_collect();
    }
    s_last_stamp = g_bk.stamp;

    /* 过点判断: 每帧都跑 (vst 坐标不依赖视觉).
     * 标记 visited_last → 立即重收集滑窗.
     * 丢视野时用旧 LIT 数据继续走 TSP 序列, 全部走完自然切 search. */
    if (s_lit_n > 0 && car_near(s_lit_seq[0].x, s_lit_seq[0].y)) {
        s_visited_last = s_lit_seq[0];
        s_visited_last_valid = true;
        lit_collect();
    }

    if (s_lit_n > 0) {
        window_lit(g);
        return;
    }
    window_search(g);
}
