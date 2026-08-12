/**
 * beacon_manager.c — 信标图像空间匹配
 *
 * 流程:
 *   1. 信标 world 坐标 → world_to_pixel() → 投影像素 (相对图像中心)
 *   2. 检测圆绝对像素 → 转相对图像中心
 *   3. 投影点 vs 检测圆: 找最近像素距离 < 门限 → 匹配
 *   4. 贪心去重: 同一 circle 不能被多个信标匹配
 *
 * 不依赖: perception 层不做任何中间投影, 所有几何运算在本模块完成
 */

#include "beacon_manager.h"
#include "config.h"
#include "core/image/projection.h"
#include <string.h>
#include <math.h>
#include <stdio.h>

/* ═══════════════════════════════════════════════════════════════
 *  信标先验 — world NWU (cm), 场地固定不变
 * ═══════════════════════════════════════════════════════════════ */

static const float g_beacon_world[BEACON_COUNT][2] = {
    {152.0f,  150.0f},
    {344.5f,  143.0f},
    {456.5f,    9.5f},
    {370.0f, -148.0f},
    {506.0f, -242.0f},
    {167.0f, -114.0f},
    { 43.0f, -216.0f},
};

/* ═══════════════════════════════════════════════════════════════
 *  状态
 * ═══════════════════════════════════════════════════════════════ */

static beacon_slot_t s_bk[BEACON_COUNT];   /* 信标槽位 */
static uint8        s_proj_n;              /* 本帧成功投影数 */
static float        s_proj_px[BEACON_COUNT]; /* 投影像素 (相对中心, 调试用) */
static float        s_proj_py[BEACON_COUNT];

void beacon_mgr_init(void) {
    memset(s_bk, 0, sizeof(s_bk));
    for (uint8 i = 0; i < BEACON_COUNT; i++) {
        s_bk[i].world.x = g_beacon_world[i][0];
        s_bk[i].world.y = g_beacon_world[i][1];
    }
}

/* ═══════════════════════════════════════════════════════════════
 *  beacon_mgr_update
 * ═══════════════════════════════════════════════════════════════ */

void beacon_mgr_update(const vec2i16_t *circles, uint8 n,
                       float car_n, float car_w,
                       float v_fwd, float v_left, float h_cm,
                       float yaw_rad, const float q[4],
                       const float R_c2b[9], const float p_cam[3])
{
    if (n > TRACKER_MAX_POINTS) n = TRACKER_MAX_POINTS;

    /* ── 检测圆: 绝对像素 → 相对图像中心 ── */
    float cr[TRACKER_MAX_POINTS][2];  /* [cx, cy] 相对中心 */
    for (uint8 i = 0; i < n; i++) {
        cr[i][0] = (float)circles[i].x - CAM_CX;
        cr[i][1] = (float)circles[i].y - CAM_CY;
    }

    float gate2 = BEACON_MATCH_PX_GATE * BEACON_MATCH_PX_GATE;

    /* ── 1. 逐信标投影 + 匹配 ── */
    s_proj_n = 0;
    for (uint8 k = 0; k < BEACON_COUNT; k++) {
        s_bk[k].matched = false;
        s_proj_px[k] = -999.0f;  /* 标记: 未投影 */
        s_proj_py[k] = -999.0f;

        /* 投影: world → 图像像素 (相对中心) */
        float px, py;
        if (!world_to_pixel(s_bk[k].world.x, s_bk[k].world.y,
                            car_n, car_w, v_fwd, v_left, h_cm,
                            yaw_rad, q,
                            R_c2b, p_cam, &px, &py)) {
            s_bk[k].confirm_count = 0;
            s_bk[k].state = BK_UNVISITED;
            continue;
        }

        s_proj_px[k] = px;
        s_proj_py[k] = py;
        s_proj_n++;

        /* 找最近检测圆 */
        float best_d2 = gate2;
        int8  best_i  = -1;
        for (uint8 i = 0; i < n; i++) {
            float dx = px - cr[i][0];
            float dy = py - cr[i][1];
            float d2 = dx * dx + dy * dy;
            if (d2 < best_d2) { best_d2 = d2; best_i = (int8)i; }
        }

        if (best_i >= 0) {
            s_bk[k].matched       = true;
            s_bk[k].circle_idx    = (uint8)best_i;
            s_bk[k].match_dist_px = sqrtf(best_d2);
            s_bk[k].matched_nw[0] = s_bk[k].world.x;
            s_bk[k].matched_nw[1] = s_bk[k].world.y;

            /* 连续 5 帧匹配才点亮 */
            if (s_bk[k].confirm_count < 5) s_bk[k].confirm_count++;
            if (s_bk[k].confirm_count >= 5) s_bk[k].state = BK_LIT;
        } else {
            s_bk[k].confirm_count = 0;
            s_bk[k].state = BK_UNVISITED;
        }
    }

    /* ── 2. 贪心去重 + 滞后 ── */
    {
        bool ci_used[TRACKER_MAX_POINTS];
        memset(ci_used, 0, sizeof(ci_used));

        /* 收集已匹配信标, 按距离升序 (曾匹配过的 +5px 滞后偏置) */
        uint8 order[BEACON_COUNT];
        uint8 m = 0;
        for (uint8 k = 0; k < BEACON_COUNT; k++)
            if (s_bk[k].matched) order[m++] = k;

        for (uint8 a = 1; a < m; a++) {
            uint8 ka = order[a];
            int8  j  = (int8)a - 1;
            float da = s_bk[ka].match_dist_px - (s_bk[ka].was_matched ? 5.0f : 0.0f);
            while (j >= 0) {
                float dj = s_bk[order[j]].match_dist_px - (s_bk[order[j]].was_matched ? 5.0f : 0.0f);
                if (dj <= da) break;
                order[j + 1] = order[j];
                j--;
            }
            order[j + 1] = ka;
        }

        /* 距离优先: circle 被占用时取消较远匹配 */
        for (uint8 a = 0; a < m; a++) {
            uint8 k  = order[a];
            uint8 ci = s_bk[k].circle_idx;
            if (ci_used[ci]) {
                s_bk[k].matched = false;
                s_bk[k].state   = BK_UNVISITED;
            } else {
                ci_used[ci] = true;
            }
        }
    }

    /* ── 3. 状态转移 ── */
    for (uint8 k = 0; k < BEACON_COUNT; k++) {
        s_bk[k].just_matched = s_bk[k].matched && !s_bk[k].was_matched;
        s_bk[k].was_matched  = s_bk[k].matched;
    }

    /* ── 调试: 匹配结果 ── */
    printf("[MATCH]");
    for (uint8 k = 0; k < BEACON_COUNT; k++) {
        if (s_bk[k].matched) {
            printf(" BK%d->C%d(%.0fpx)", k, s_bk[k].circle_idx, s_bk[k].match_dist_px);
        }
    }
    printf("\n");
}

/* ═══════════════════════════════════════════════════════════════
 *  调试: 仅投影, 不依赖图像帧
 * ═══════════════════════════════════════════════════════════════ */

void beacon_mgr_print_proj(float car_n, float car_w,
                           float v_fwd, float v_left, float h_cm,
                           float yaw_rad, const float q[4],
                           const float R_c2b[9], const float p_cam[3]) {
    printf("[BCN]");
    for (uint8 k = 0; k < BEACON_COUNT; k++) {
        float px, py;
        if (world_to_pixel(s_bk[k].world.x, s_bk[k].world.y,
                           car_n, car_w, v_fwd, v_left, h_cm,
                           yaw_rad, q,
                           R_c2b, p_cam, &px, &py)) {
            printf(" BK%d:%.0f,%.0f", k, px, py);
        }
    }
    printf("\n");
}

/* ═══════════════════════════════════════════════════════════════
 *  查询
 * ═══════════════════════════════════════════════════════════════ */

const beacon_slot_t *beacon_mgr_slots(void) { return s_bk; }

uint8 beacon_mgr_proj_count(void) { return s_proj_n; }

const float *beacon_mgr_proj_px(uint8 i) {
    static float out[2];
    if (i < s_proj_n) { out[0] = s_proj_px[i]; out[1] = s_proj_py[i]; }
    else              { out[0] = -999.0f; out[1] = -999.0f; }
    return out;
}
