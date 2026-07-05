#include "tracker.h"
#include "config.h"
#include <string.h>
#include <math.h>

/* ═══════════════════════════════════════════════════════════════
 *  目标点管理器
 *
 *  每帧: KF predict → 双路去重 → GNN 匹配 → KF update → birth/death
 *
 *  KF:   2D 固定点 + 微漂, 对角 P (north/west 独立)
 *  GNN:  N×M Mahalanobis → 堆排序 → greedy 从小到大
 *  Birth: 落单测量 → 候选 → 3 帧确认 → 分配 ID
 *  Death: 落单估计 → 10 帧丢失 → 删除
 * ═══════════════════════════════════════════════════════════════ */

#define KF_Q        0.1f     /* 目标微漂噪声 (cm²) */
#define KF_R        25.0f    /* 量测噪声 (cm²), σ=5cm */
#define KF_P0       100.0f   /* 新目标初始方差 */
#define CHI2_95     5.991f   /* χ²(2) 95% 门限 */
#define MERGE_DIST  30.0f    /* 双路去重阈值 (cm) */
#define CONFIRM     3        /* 确认所需连续匹配帧数 */
#define MISS_MAX    10       /* 删除所需连续丢失帧数 */

typedef struct {
    vec2f_t pos;             /* KF 估计 (north, west, cm) */
    float   p00, p11;        /* 对角 P */
    uint8   id;              /* 永久 ID */
    uint8   hit_cnt;         /* 连续匹配帧数 (确认用) */
    uint8   miss_cnt;        /* 连续丢失帧数 (删除用) */
    bool    active;          /* 已确认? */
} target_t;

static target_t s_tg[TRACKER_MAX_POINTS];
static uint8    s_next_id;

void tracker_init(void) {
    memset(s_tg, 0, sizeof(s_tg));
    s_next_id = 1;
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

/* ── 双路去重: 同一物理点的两个测量 → 加权平均, 标记移除 ── */
static uint8 dedup(vec2f_t *det, uint8 n) {
    float th2 = MERGE_DIST * MERGE_DIST;
    for (uint8 i = 0; i < n; i++) {
        if (det[i].x < -1e9f) continue;
        for (uint8 j = i + 1; j < n; j++) {
            if (det[j].x < -1e9f) continue;
            float dx = det[i].x - det[j].x, dy = det[i].y - det[j].y;
            if (dx*dx + dy*dy < th2) {
                det[i].x = 0.5f * (det[i].x + det[j].x);
                det[i].y = 0.5f * (det[i].y + det[j].y);
                det[j].x = -1e10f;  /* 哨兵: 删除 */
            }
        }
    }
    uint8 m = 0;
    for (uint8 i = 0; i < n; i++)
        if (det[i].x > -1e9f) det[m++] = det[i];
    return m;
}

/* ── 闲置 slot ── */
static int8 find_slot(void) {
    for (uint8 i = 0; i < TRACKER_MAX_POINTS; i++)
        if (!s_tg[i].active && s_tg[i].id == 0) return (int8)i;
    return -1;
}

/* ═══════════════════════════════════════════════════════════════
 *  tracker_update
 * ═══════════════════════════════════════════════════════════════ */

void tracker_update(const vec2f_t *det, uint8 n) {
    /* 0. 裁剪 + 去重 */
    if (n > TRACKER_MAX_POINTS) n = TRACKER_MAX_POINTS;
    vec2f_t d[TRACKER_MAX_POINTS];
    memcpy(d, det, n * sizeof(vec2f_t));
    n = dedup(d, n);

    /* 1. 所有活跃目标 → predict */
    for (uint8 i = 0; i < TRACKER_MAX_POINTS; i++)
        if (s_tg[i].active) kf_predict(&s_tg[i]);

    /* 2. GNN 匹配: 构建堆, 按 d² 排序, greedy */
    bool m_match[TRACKER_MAX_POINTS] = {0};
    bool t_match[TRACKER_MAX_POINTS] = {0};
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

    /* greedy: d² 从小到大, 双方均未匹配 → 配对成功 */
    for (uint8 k = 0; k < np; k++) {
        uint8 ti = heap[k].ti, mi = heap[k].mi;
        if (t_match[ti] || m_match[mi]) continue;
        kf_update(&s_tg[ti], d[mi].x, d[mi].y);
        s_tg[ti].hit_cnt++;
        s_tg[ti].miss_cnt = 0;
        t_match[ti] = true;
        m_match[mi] = true;
        /* 候选转正 */
        if (!s_tg[ti].active && s_tg[ti].hit_cnt >= CONFIRM) {
            s_tg[ti].active = true;
        }
    }

    /* 3. 未匹配的活跃目标: miss++ */
    for (uint8 ti = 0; ti < TRACKER_MAX_POINTS; ti++) {
        if (!s_tg[ti].active || t_match[ti]) continue;
        s_tg[ti].miss_cnt++;
        s_tg[ti].hit_cnt = 0;
        if (s_tg[ti].miss_cnt >= MISS_MAX) {
            memset(&s_tg[ti], 0, sizeof(target_t));  /* 删除 */
        }
    }

    /* 4. 未匹配的测量: birth 候选 */
    for (uint8 mi = 0; mi < n; mi++) {
        if (m_match[mi]) continue;
        int8 slot = find_slot();
        if (slot < 0) break;  /* 满了 */

        s_tg[slot].pos    = d[mi];
        s_tg[slot].p00    = KF_P0;
        s_tg[slot].p11    = KF_P0;
        s_tg[slot].id     = s_next_id++;
        s_tg[slot].hit_cnt = 1;
        s_tg[slot].miss_cnt = 0;
        s_tg[slot].active  = false;  /* 候选, 等 CONFIRM */
        if (s_next_id == 0) s_next_id = 1;
    }
}

/* ═══════════════════════════════════════════════════════════════
 *  查询
 * ═══════════════════════════════════════════════════════════════ */

uint8 tracker_count(void) {
    uint8 c = 0;
    for (uint8 i = 0; i < TRACKER_MAX_POINTS; i++)
        if (s_tg[i].active) c++;
    return c;
}

bool tracker_get(uint8 idx, vec2f_t *pos, uint8 *id) {
    uint8 c = 0;
    for (uint8 i = 0; i < TRACKER_MAX_POINTS; i++) {
        if (!s_tg[i].active) continue;
        if (c == idx) {
            *pos = s_tg[i].pos;
            *id  = s_tg[i].id;
            return true;
        }
        c++;
    }
    return false;
}
