#include "beacon_mgr.h"
#include "config.h"
#include "core/image/projection.h"
#include <string.h>
#include <math.h>
#include <stdio.h>

static const vec2f_t g_beacon_list[BEACON_COUNT] = {
    {BEACON_0_N, BEACON_0_W},
    {BEACON_1_N, BEACON_1_W},
    {BEACON_2_N, BEACON_2_W},
    {BEACON_3_N, BEACON_3_W},
};

static beacon_slot_t s_bk[BEACON_COUNT];
static uint8   s_sel = 255;
static vec2f_t s_target;
static uint8   s_last_visited = 255;  /* 上一个到达的信标, search时排除 */

void beacon_mgr_init(void) {
    memset(s_bk, 0, sizeof(s_bk));
    for (uint8 i = 0; i < BEACON_COUNT; i++) s_bk[i].world = g_beacon_list[i];
}

/* ═══════════════════════════════════════════════════════════════
 *  beacon_mgr_update
 * ═══════════════════════════════════════════════════════════════ */
void beacon_mgr_update(const vec2f_t *circles, uint8 n,
                        float plane_n, float plane_w, float yaw) {
    if (n > TRACKER_MAX_POINTS) n = TRACKER_MAX_POINTS;

    /* 0. cooldown 递减 */
    for (uint8 k = 0; k < BEACON_COUNT; k++) {
        if (s_bk[k].cooldown > 0) s_bk[k].cooldown--;
    }

    /* 1. 投影 + 匹配 + 更新状态 */
    for (uint8 k = 0; k < BEACON_COUNT; k++) {
        float dn = s_bk[k].world.x - plane_n;
        float dw = s_bk[k].world.y - plane_w;
        world_to_ground(&s_bk[k].proj_body.x, &s_bk[k].proj_body.y, dn, dw, yaw);
        s_bk[k].world_dist = sqrtf(dn*dn + dw*dw);
        s_bk[k].matched = false;

        /* 匹配: 找最近 circle */
        float best_d2 = BEACON_MATCH_GATE * BEACON_MATCH_GATE;
        int8  best_i  = -1;
        for (uint8 i = 0; i < n; i++) {
            float dx = circles[i].x - s_bk[k].proj_body.x;
            float dy = circles[i].y - s_bk[k].proj_body.y;
            float d2 = dx*dx + dy*dy;
            if (d2 < best_d2) { best_d2 = d2; best_i = (int8)i; }
        }
        if (best_i >= 0) {
            s_bk[k].matched    = true;
            s_bk[k].circle_idx = (uint8)best_i;
            s_bk[k].match_dist = sqrtf(best_d2);
            s_bk[k].state = BK_LIT;  /* 匹配到 = 灯亮着 */
        }
    }

    /* 2. 到达检测: 选中目标距离 < 死区 → 还原 + 冷却 + 释放锁 */
    if (s_sel != 255) {
        float d = sqrtf(s_bk[s_sel].proj_body.x * s_bk[s_sel].proj_body.x
                      + s_bk[s_sel].proj_body.y * s_bk[s_sel].proj_body.y);
        if (d < BEACON_MIN_RANGE) {
            s_last_visited = s_sel;
            s_bk[s_sel].state    = BK_UNVISITED;
            s_bk[s_sel].cooldown = BEACON_COOLDOWN_FRAMES;
            s_sel = 255;  /* 释放锁 */
        }
    }

    /* 3. 选点 — 锁定目标 + 软切换 */
    if (s_sel != 255) {
        /* 已有目标。若本帧 matched, 更新实测位置 */
        if (s_bk[s_sel].matched) {
            s_target = circles[s_bk[s_sel].circle_idx];
        }

        /* 找视野内最近的 LIT 信标 (排除 cooldown) */
        float cand_dist = 1e9f;
        uint8 cand_k    = 255;
        for (uint8 k = 0; k < BEACON_COUNT; k++) {
            if (s_bk[k].state == BK_LIT && s_bk[k].matched
                && s_bk[k].cooldown == 0 && s_bk[k].match_dist < cand_dist) {
                cand_dist = s_bk[k].match_dist; cand_k = k;
            }
        }

        /* 如果存在另一个信标, 且比当前目标近超过阈值 → 切过去 */
        if (cand_k != 255 && cand_k != s_sel) {
            float cur_dist = s_bk[s_sel].matched ? s_bk[s_sel].match_dist
                                                  : s_bk[s_sel].world_dist;
            if (cur_dist > cand_dist + BEACON_SWITCH_THRESHOLD) {
                s_sel = cand_k;
                s_target = circles[s_bk[s_sel].circle_idx];
            }
        }
        return;  /* 保持当前锁 */
    }

    /* s_sel == 255: 无目标, 选一个 */
    float best = 1e9f;

    /* ① LIT + matched + cooldown==0 → 选最近的 (实测位置) */
    for (uint8 k = 0; k < BEACON_COUNT; k++) {
        if (s_bk[k].state == BK_LIT && s_bk[k].matched
            && s_bk[k].cooldown == 0 && s_bk[k].match_dist < best) {
            best = s_bk[k].match_dist; s_sel = k;
        }
    }
    if (s_sel != 255) {
        s_target = circles[s_bk[s_sel].circle_idx];   /* 实测位置 */
        return;
    }

    /* ② LIT + cooldown==0 → 选 world 距离最近的 (即使不在视野内) */
    for (uint8 k = 0; k < BEACON_COUNT; k++) {
        if (s_bk[k].state == BK_LIT && s_bk[k].cooldown == 0
            && s_bk[k].world_dist < best) {
            best = s_bk[k].world_dist; s_sel = k;
        }
    }
    if (s_sel != 255) {
        s_target = s_bk[s_sel].proj_body;             /* 投影, 盲飞 */
        return;
    }

    /* ③ 全无: s_sel=255, 上层调 search_pos() */
}

/* ═══════════════════════════════════════════════════════════════
 *  查询
 * ═══════════════════════════════════════════════════════════════ */

uint8   beacon_mgr_selected(void)       { return s_sel; }
vec2f_t beacon_mgr_target_body(void)    { return s_target; }
const beacon_slot_t *beacon_mgr_slots(void) { return s_bk; }

/* ═══════════════════════════════════════════════════════════════
 *  搜索: 视野外 + 未访问的信标中, 最密集区域的中心 (排除刚去过的)
 * ═══════════════════════════════════════════════════════════════ */
vec2f_t beacon_mgr_search_pos(void) {
    float cluster_r2 = BEACON_CLUSTER_RADIUS * BEACON_CLUSTER_RADIUS;
    uint8   best_n = 0;
    vec2f_t best_center = {0};

    for (uint8 i = 0; i < BEACON_COUNT; i++) {
        if (s_bk[i].cooldown > 0) continue;      /* 刚去过的, 排除 */
        if (s_bk[i].matched)     continue;        /* 本帧在视野内, 不需要搜 */

        /* 计算该信标周围的簇大小 (world 坐标系) */
        float sum_x = 0, sum_y = 0;
        uint8 n = 0;
        for (uint8 j = 0; j < BEACON_COUNT; j++) {
            if (s_bk[j].cooldown > 0) continue;   /* 排除刚去过的 */
            float dx = g_beacon_list[j].x - g_beacon_list[i].x;
            float dy = g_beacon_list[j].y - g_beacon_list[i].y;
            if (dx*dx + dy*dy < cluster_r2) {
                sum_x += g_beacon_list[j].x;
                sum_y += g_beacon_list[j].y;
                n++;
            }
        }
        if (n > best_n) {
            best_n = n;
            best_center.x = sum_x / (float)n;
            best_center.y = sum_y / (float)n;
        }
    }

    /* 无可用簇 → 返回 sentinel */
    if (best_n == 0) {
        vec2f_t none = { INFINITY, INFINITY };
        return none;
    }
    return best_center;
}

/* CSV */
void beacon_mgr_print_csv(void) {
    static const char *state_str[] = {"U","L","V"};
    uint8 sel = s_sel;
    for (uint8 k = 0; k < BEACON_COUNT; k++) {
        printf("BK%d,%.0f,%.0f,%s,%c,%d,%.1f,%.0f,%.0f,%u%s",
            k, (double)s_bk[k].world.x, (double)s_bk[k].world.y,
            state_str[s_bk[k].state],
            s_bk[k].matched ? 'Y' : 'N',
            s_bk[k].matched ? (int)s_bk[k].circle_idx : -1,
            (double)s_bk[k].match_dist,
            (double)s_bk[k].proj_body.x, (double)s_bk[k].proj_body.y,
            (unsigned)s_bk[k].cooldown,
            (k < BEACON_COUNT - 1) ? "  " : "");
    }
    printf("SEL=%d\r\n", sel == 255 ? -1 : (int)sel);
}
