#include "beacon_mgr.h"
#include "fov_check.h"
#include "config.h"
#include "core/beacon_state.h"
#include <string.h>
#include <math.h>
#include <stdio.h>

static const vec2f_t g_beacon_list[BEACON_COUNT] = {
    {BEACON_0_N, BEACON_0_W},
    {BEACON_1_N, BEACON_1_W},
    {BEACON_2_N, BEACON_2_W},
    {BEACON_3_N, BEACON_3_W},
    {BEACON_4_N, BEACON_4_W},
};

static beacon_slot_t s_bk[BEACON_COUNT];

/* circle→world 结果快照, 供外部打印 */
static uint8  s_cw_n;
static vec2f_t s_cw[TRACKER_MAX_POINTS];

void beacon_mgr_init(void) {
    memset(s_bk, 0, sizeof(s_bk));
    for (uint8 i = 0; i < BEACON_COUNT; i++) s_bk[i].world = g_beacon_list[i];
    fov_init();
}

/* ═══════════════════════════════════════════════════════════════
 *  beacon_mgr_update
 * ═══════════════════════════════════════════════════════════════ */
void beacon_mgr_update(const vec2f_t *circles, uint8 n,
                         float v_fwd, float v_left,
                         float car_n, float car_w, float yaw,
                         const float R_c2b[9], const float L[9],
                         const float p_lvl[3], float h_cm) {
    if (n > TRACKER_MAX_POINTS) n = TRACKER_MAX_POINTS;
    float c = cosf(yaw), s = sinf(yaw);
    fov_update(R_c2b, L, p_lvl, h_cm, v_fwd, v_left, car_n, car_w, yaw);


    /* 1. circle→world (以车为参考, 飞机位置消掉) */
    vec2f_t cw[TRACKER_MAX_POINTS];  /* circle 世界坐标 */
    for (uint8 i = 0; i < n; i++) {
        float dx = circles[i].x - v_fwd;   /* circle 相对 V */
        float dy = circles[i].y - v_left;
        cw[i].x = car_n + (dx * c - dy * s);   /* body→world 旋转 */
        cw[i].y = car_w + (dx * s + dy * c);
    }
    s_cw_n = n;
    for (uint8 i = 0; i < n; i++) s_cw[i] = cw[i];

    /* 2. 全局贪心匹配: 排 B×C 距离, 从小到大配对, 每对只用一次 */
    {
        float d2_mat[BEACON_COUNT][TRACKER_MAX_POINTS];
        float gate2 = BEACON_MATCH_GATE * BEACON_MATCH_GATE;
        bool  bk_used[BEACON_COUNT] = {0};
        bool  ci_used[TRACKER_MAX_POINTS] = {0};

        /* 计算所有距离 */
        for (uint8 k = 0; k < BEACON_COUNT; k++) {
            s_bk[k].matched = false;
            for (uint8 i = 0; i < n; i++) {
                float dx = cw[i].x - s_bk[k].world.x;
                float dy = cw[i].y - s_bk[k].world.y;
                d2_mat[k][i] = dx*dx + dy*dy;
            }
        }

        /* 贪心: 取最小的未使用的对 */
        for (uint8 r = 0; r < BEACON_COUNT * n; r++) {
            float best_d2 = gate2;
            int8  best_k = -1, best_i = -1;
            for (uint8 k = 0; k < BEACON_COUNT; k++) {
                if (bk_used[k]) continue;
                for (uint8 i = 0; i < n; i++) {
                    if (ci_used[i]) continue;
                    if (d2_mat[k][i] < best_d2) { best_d2 = d2_mat[k][i]; best_k = k; best_i = i; }
                }
            }
            if (best_k < 0) break;  /* 无更多可匹配对 */
            bk_used[best_k] = true;
            ci_used[best_i] = true;
            s_bk[best_k].matched    = true;
            s_bk[best_k].circle_idx = (uint8)best_i;
            s_bk[best_k].match_dist = sqrtf(best_d2);
            s_bk[best_k].matched_nw[0] = cw[best_i].x;
            s_bk[best_k].matched_nw[1] = cw[best_i].y;
            s_bk[best_k].state = BK_LIT;
        }
    }

    /* 计算 world 距离 (全部信标) */
    for (uint8 k = 0; k < BEACON_COUNT; k++) {
        float dn = s_bk[k].world.x - car_n;
        float dw = s_bk[k].world.y - car_w;
        s_bk[k].world_dist = sqrtf(dn*dn + dw*dw);
    }

    /* 2.5 可见性标记 (匹配前) */
    for (uint8 k = 0; k < BEACON_COUNT; k++) {
        s_bk[k].visible = (s_bk[k].world_dist <= BEACON_MAX_RANGE)
                       && fov_contains(s_bk[k].world.x, s_bk[k].world.y);
    }

    /* 3. 匹配变化检测: 本帧新匹配 → just_matched (供bearing清hidden) */
    for (uint8 k = 0; k < BEACON_COUNT; k++) {
        s_bk[k].just_matched = (s_bk[k].matched && s_bk[k].state == BK_UNVISITED);  /* UNVISITED→LIT */
        /* 之前隐藏(位置删点)的信标重新匹配 → 也是 just_matched */
        if (s_bk[k].matched && s_bk[k].state == BK_LIT && !s_bk[k].was_matched)
            s_bk[k].just_matched = true;
        s_bk[k].was_matched = s_bk[k].matched;
    }
}

const beacon_slot_t *beacon_mgr_slots(void) { return s_bk; }

uint8 beacon_mgr_circle_count(void) { return s_cw_n; }
const float *beacon_mgr_circle_world(uint8 i) {
    static float out[2];
    if (i < s_cw_n) { out[0] = s_cw[i].x; out[1] = s_cw[i].y; }
    else { out[0] = 0; out[1] = 0; }
    return out;
}

/* CSV */
void beacon_mgr_print_csv(void) {
    static const char *state_str[] = {"U","L"};
    for (uint8 k = 0; k < BEACON_COUNT; k++) {
        printf("BK%d,%.0f,%.0f,%s,%c,%d,%.1f,%u%s",
            k, (double)s_bk[k].world.x, (double)s_bk[k].world.y,
            state_str[s_bk[k].state],
            s_bk[k].matched ? 'Y' : 'N',
            s_bk[k].matched ? (int)s_bk[k].circle_idx : -1,
            (double)s_bk[k].match_dist,
            (unsigned)s_bk[k].explored,
            (k < BEACON_COUNT - 1) ? "  " : "");
    }
    printf("\r\n");
}
