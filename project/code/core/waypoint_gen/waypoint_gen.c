/**
 * waypoint_gen.c — 窗口生成
 *
 * LIT池非空 → window_lit():  TSP序列 + 推测放行
 * LIT池空   → window_search(): 簇 + fallback轮转
 */
#include "waypoint_gen.h"
#include "core/beacon_state.h"
#include "core/tsp/tsp.h"
#include <string.h>
#include <math.h>
#include <stdio.h>

#define WP_MAX 16
#define PASS_RADIUS   0.15f
#define PASS_RADIUS2  (PASS_RADIUS * PASS_RADIUS)
#define SPEC_TIMEOUT  4
#define CLUSTER_R2    (300.0f * 300.0f)

/* ── car位置 ── */
static float s_cx, s_cy;       /* 当前 (m) */
static float s_px, s_py;       /* 上一帧 (m) */

/* ── LIT状态 ── */
static waypoint_t s_lit_seq[WP_MAX];
static uint8      s_lit_n;
static uint8      s_lit_prev[BK_MAX];
static bool       s_inited;

/* ── 推测放行 ── */
static bool   s_spec;
static float  s_spec_bn, s_spec_bw;
static uint16 s_spec_timer;

/* ── fallback轮转 ── */
static uint8 s_fb_idx;

/* ── 辅助 ── */
static bool line_hits_circle(float px, float py, float cx, float cy,
                              float tx, float ty, float r2) {
    float abx = cx - px, aby = cy - py;
    float ab2 = abx*abx + aby*aby;
    if (ab2 < 1e-12f) return false;
    float t = ((tx - px)*abx + (ty - py)*aby) / ab2;
    if (t < 0.0f) t = 0.0f; else if (t > 1.0f) t = 1.0f;
    float nx = px + t*abx, ny = py + t*aby;
    return (tx - nx)*(tx - nx) + (ty - ny)*(ty - ny) < r2;
}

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

/* ═══════════════════════════════════════════════════════════════
 *  window_lit — LIT巡点: TSP序列 + 推测放行 → 3点窗口
 * ═══════════════════════════════════════════════════════════════ */
static void window_lit(waypoint_t g[3]) {
    if (s_lit_n == 0) return;

    /* ── 推测放行: 车穿过首点 → 跳过等视觉确认 ── */
    if (!s_spec && s_lit_n > 1) {
        if (line_hits_circle(s_px, s_py, s_cx, s_cy,
                              s_lit_seq[0].x, s_lit_seq[0].y, PASS_RADIUS2)) {
            s_spec = true; s_spec_timer = 0;
            s_spec_bn = s_lit_seq[0].x; s_spec_bw = s_lit_seq[0].y;
            for (uint8 i = 0; i < g_bk.beacon_count && i < BK_MAX; i++) {
                if (fabsf(g_bk.beacons[i].world_n - s_lit_seq[0].x) < 0.05f
                    && fabsf(g_bk.beacons[i].world_w - s_lit_seq[0].y) < 0.05f) {
                    g_bk.beacons[i].passed = true; break;
                }
            }
            printf("WP:spec advance\r\n");
        }
    }

    if (s_spec) {
        g[0] = s_lit_seq[1];
        g[1] = (2 < s_lit_n) ? s_lit_seq[2] : s_lit_seq[1];
        g[2] = g[1];

        bool ok = false;
        for (uint8 i = 0; i < g_bk.beacon_count && i < BK_MAX; i++) {
            if (fabsf(g_bk.beacons[i].world_n - s_spec_bn) < 0.02f
                && fabsf(g_bk.beacons[i].world_w - s_spec_bw) < 0.02f
                && g_bk.beacons[i].state != BK_ST_LIT) { ok = true; break; }
        }
        if (ok) {
            s_spec = false; lit_save();
            printf("WP:spec confirmed\r\n");
            uint8 i1 = (1 < s_lit_n) ? 1 : s_lit_n - 1;
            uint8 i2 = (2 < s_lit_n) ? 2 : s_lit_n - 1;
            g[0] = s_lit_seq[0]; g[1] = s_lit_seq[i1]; g[2] = s_lit_seq[i2];
        } else if (++s_spec_timer > SPEC_TIMEOUT) {
            s_spec = false;
            printf("WP:spec timeout revert\r\n");
            waypoint_t tmp[WP_MAX];
            tmp[0].x = s_spec_bn; tmp[0].y = s_spec_bw;
            for (uint8 i = 0; i < s_lit_n && i+1 < WP_MAX; i++) tmp[i+1] = s_lit_seq[i];
            tsp_solve((tsp_point_t *)s_lit_seq, (const tsp_point_t *)tmp, s_lit_n + 1, s_cx, s_cy);
            s_lit_n = s_lit_n + 1;
            uint8 i1 = (1 < s_lit_n) ? 1 : s_lit_n - 1;
            uint8 i2 = (2 < s_lit_n) ? 2 : s_lit_n - 1;
            g[0] = s_lit_seq[0]; g[1] = s_lit_seq[i1]; g[2] = s_lit_seq[i2];
        }
        return;
    }

    /* 正常输出 */
    uint8 i1 = (1 < s_lit_n) ? 1 : s_lit_n - 1;
    uint8 i2 = (2 < s_lit_n) ? 2 : s_lit_n - 1;
    g[0] = s_lit_seq[0]; g[1] = s_lit_seq[i1]; g[2] = s_lit_seq[i2];
}

/* ═══════════════════════════════════════════════════════════════
 *  window_search — 探索: 簇 → fallback轮转
 * ═══════════════════════════════════════════════════════════════ */
static void window_search(waypoint_t g[3]) {
    uint8 n = (g_bk.beacon_count < BK_MAX) ? g_bk.beacon_count : BK_MAX;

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

void waypoint_gen_set_car(float wx_cm, float wy_cm) {
    s_px = s_cx; s_py = s_cy;
    s_cx = wx_cm * 0.01f; s_cy = wy_cm * 0.01f;
}

void waypoint_gen_window(waypoint_t g[3]) {
    static uint32 s_last_stamp;

    if (!s_inited) {
        s_inited = true; s_lit_n = 0; s_spec = false;
        memset(s_lit_seq, 0, sizeof(s_lit_seq));
        memset(s_lit_prev, 0, sizeof(s_lit_prev));
        lit_save(); lit_collect();
        s_last_stamp = g_bk.stamp;
    }

    if (g_bk.stamp != s_last_stamp) {
        if (lit_changed() || s_lit_n == 0) {
            lit_save(); lit_collect();
            printf("WP:rebuild n=%u\r\n", s_lit_n);
        }
    }
    s_last_stamp = g_bk.stamp;

    if (s_lit_n > 0) { window_lit(g); return; }
    window_search(g);
}
