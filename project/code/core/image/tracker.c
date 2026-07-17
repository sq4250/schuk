#include "tracker.h"
#include "config.h"
#include <string.h>
#include <math.h>
#include <stdio.h>

/* ═══════════════════════════════════════════════════════════════
 *  目标点管理器
 *
 *  每帧: KF predict → GNN 单 pass (测1估N) → birth/death
 *
 *  KF:   2D 固定点 + 微漂, 对角 P (north/west 独立)
 *  GNN:  N×M Mahalanobis → d²升序, greedy: 测量不重用, 估计可吸收多条
 *  Birth: 落单测量 → 空槽 → 候选 → 3 帧确认
 *  Death: 活跃 10 帧无命中 / 候选 5 帧无命中 → 清空槽位
 *
 *  ID = 槽下标 (0~7), O(1) 查询
 * ═══════════════════════════════════════════════════════════════ */

#define KF_Q        0.1f     /* 目标微漂噪声 (cm²) */
#define KF_R        25.0f    /* 量测噪声 (cm²), σ=5cm */
#define KF_P0       100.0f   /* 新目标初始方差 */
#define CHI2_95     5.991f   /* χ²(2) 95% 门限 */
#define CONFIRM     3        /* 确认所需连续匹配帧数 */
#define MISS_MAX    10       /* 删除所需连续丢失帧数 */

typedef struct {
    vec2f_t pos;             /* KF 估计 (north, west, cm) */
    float   p00, p11;        /* 对角 P */
    uint8   hit_cnt;         /* 连续匹配帧数 (确认用) */
    uint8   miss_cnt;        /* 连续丢失帧数 (删除用) */
    bool    active;          /* 已确认? */
} target_t;

static target_t s_tg[TRACKER_MAX_POINTS];

void tracker_init(void) {
    memset(s_tg, 0, sizeof(s_tg));
}

/* ── KF predict ── */
static void kf_predict(target_t *t) {
    t->p00 += KF_Q;
    t->p11 += KF_Q;
}

/* ── KF update ── */
static void kf_update(target_t *t, float mx, float my) {
    float Sx = t->p00 + KF_R, Sy = t->p11 + KF_R;
    float Kx = t->p00 / Sx,  Ky = t->p11 / Sy;
    t->pos.x += Kx * (mx - t->pos.x);
    t->pos.y += Ky * (my - t->pos.y);
    t->p00 = (1.0f - Kx) * t->p00;
    t->p11 = (1.0f - Ky) * t->p11;
}

/* ── Mahalanobis 距离 ── */
static float mahal(const target_t *t, float mx, float my) {
    float dx = mx - t->pos.x, dy = my - t->pos.y;
    return dx*dx / (t->p00 + KF_R) + dy*dy / (t->p11 + KF_R);
}

/* ── 找空槽: hit_cnt==0 即从未使用 ── */
static int8 find_empty(void) {
    for (uint8 i = 0; i < TRACKER_MAX_POINTS; i++)
        if (!s_tg[i].active && s_tg[i].hit_cnt == 0) return (int8)i;
    return -1;
}

/* ═══════════════════════════════════════════════════════════════
 *  tracker_update
 * ═══════════════════════════════════════════════════════════════ */

void tracker_update(const vec2f_t *det, uint8 n) {
    /* 0. 裁剪 */
    if (n > TRACKER_MAX_POINTS) n = TRACKER_MAX_POINTS;
    vec2f_t d[TRACKER_MAX_POINTS];
    memcpy(d, det, n * sizeof(vec2f_t));

    /* 1. 所有活跃目标 → predict */
    for (uint8 i = 0; i < TRACKER_MAX_POINTS; i++)
        if (s_tg[i].active) kf_predict(&s_tg[i]);

    /* 2. GNN 单 pass: 构建 heap, d² 升序, greedy (测不重用, 估可多收) */
    bool m_used[TRACKER_MAX_POINTS] = {0};
    bool t_hit[TRACKER_MAX_POINTS]  = {0};
    uint8 np = 0;
    struct { float d2; uint8 ti, mi; } heap[TRACKER_MAX_POINTS * TRACKER_MAX_POINTS];

    for (uint8 ti = 0; ti < TRACKER_MAX_POINTS; ti++) {
        if (!s_tg[ti].active) continue;
        for (uint8 mi = 0; mi < n; mi++) {
            float d2 = mahal(&s_tg[ti], d[mi].x, d[mi].y);
            if (d2 < CHI2_95) {
                heap[np].d2 = d2; heap[np].ti = ti; heap[np].mi = mi;
                np++;
            }
        }
    }

    /* 插入排序: 从小到大 */
    for (uint8 i = 1; i < np; i++) {
        typeof(heap[0]) key = heap[i];
        int8 j = (int8)i - 1;
        while (j >= 0 && heap[j].d2 > key.d2) { heap[j+1] = heap[j]; j--; }
        heap[j+1] = key;
    }

    /* greedy: d² 从小到大, 测量不重用, 目标可吸收多条 */
    for (uint8 k = 0; k < np; k++) {
        uint8 ti = heap[k].ti, mi = heap[k].mi;
        if (m_used[mi]) continue;
        kf_update(&s_tg[ti], d[mi].x, d[mi].y);
        s_tg[ti].hit_cnt++;
        s_tg[ti].miss_cnt = 0;
        m_used[mi] = true;
        t_hit[ti]  = true;
        /* 候选转正 */
        if (!s_tg[ti].active && s_tg[ti].hit_cnt >= CONFIRM) {
            s_tg[ti].active = true;
        }
    }

    /* 3. 活跃目标无命中: miss++ */
    for (uint8 ti = 0; ti < TRACKER_MAX_POINTS; ti++) {
        if (!s_tg[ti].active || t_hit[ti]) continue;
        s_tg[ti].miss_cnt++;
        s_tg[ti].hit_cnt = 0;
        if (s_tg[ti].miss_cnt >= MISS_MAX) {
            memset(&s_tg[ti], 0, sizeof(target_t));  /* 删除, 槽释放 */
        }
    }

    /* 4. 候选超时: 未匹配的候选 miss++ 并超时删除 */
    for (uint8 ti = 0; ti < TRACKER_MAX_POINTS; ti++) {
        if (s_tg[ti].active || s_tg[ti].hit_cnt == 0) continue;
        if (!t_hit[ti]) {
            s_tg[ti].miss_cnt++;
            if (s_tg[ti].miss_cnt >= CONFIRM + 2)  /* 5 帧未确认 → 删除 */
                memset(&s_tg[ti], 0, sizeof(target_t));
        }
    }

    /* 5. 落单测量: birth → 空槽 → 候选 */
    for (uint8 mi = 0; mi < n; mi++) {
        if (m_used[mi]) continue;
        int8 slot = find_empty();
        if (slot < 0) break;

        s_tg[slot].pos      = d[mi];
        s_tg[slot].p00      = KF_P0;
        s_tg[slot].p11      = KF_P0;
        s_tg[slot].hit_cnt  = 1;
        s_tg[slot].miss_cnt = 0;
        s_tg[slot].active   = false;   /* 候选, 等 CONFIRM */
    }
}

/* ═══════════════════════════════════════════════════════════════
 *  查询
 * ═══════════════════════════════════════════════════════════════ */

bool tracker_get(uint8 id, vec2f_t *pos) {
    if (id >= TRACKER_MAX_POINTS || !s_tg[id].active) return false;
    *pos = s_tg[id].pos;
    return true;
}

uint8 tracker_count(void) {
    uint8 c = 0;
    for (uint8 i = 0; i < TRACKER_MAX_POINTS; i++)
        if (s_tg[i].active) c++;
    return c;
}

bool tracker_nth(uint8 idx, vec2f_t *pos, uint8 *id) {
    uint8 c = 0;
    for (uint8 i = 0; i < TRACKER_MAX_POINTS; i++) {
        if (!s_tg[i].active) continue;
        if (c == idx) {
            *pos = s_tg[i].pos;
            *id  = i;
            return true;
        }
        c++;
    }
    return false;
}

/* ── CSV 调试: "<out>,<cand>,id0,n0,w0,..." (固定 4 目标 ×3 字段 = 12 列) ── */
void tracker_print_csv(void) {
    uint8 n = tracker_count();

    /* 候选计数 */
    uint8 cand = 0;
    for (uint8 i = 0; i < TRACKER_MAX_POINTS; i++) {
        if (!s_tg[i].active && s_tg[i].hit_cnt > 0) cand++;
    }

    /* tracker debug disabled — uncomment when needed
    printf("%d,%d", n, cand);
    for (uint8 i = 0; i < 4; i++) {
        vec2f_t pos; uint8 id;
        if (tracker_nth(i, &pos, &id)) {
            printf(",%d,%.1f,%.1f", id, (double)pos.x, (double)pos.y);
        } else {
            printf(",-1,0,0");
        }
    }
    */
}
