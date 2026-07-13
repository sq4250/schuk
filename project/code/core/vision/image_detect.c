#include "image_detect.h"
#include "config.h"
#include <string.h>
#include <math.h>

#ifndef M_PI_F
#define M_PI_F 3.14159265358979323846f
#endif

/* ── 内部类型 ── */
typedef struct {
    uint32 sum_x, sum_y, sum_xx, sum_xy, sum_yy;
    int16  bbox_xmin, bbox_ymin, bbox_xmax, bbox_ymax;
    uint16 area;
    bool   is_valid;
} comp_info_t;
typedef struct {
    int16 xmin, ymin, xmax, ymax;
    bool  is_valid;
} excl_region_t;
typedef struct { uint8 parent[MAX_LABELS + 1]; uint8 rank[MAX_LABELS + 1]; } uf_t;

/* ── 全局缓冲区 ── */
static uint8      s_label[IMG_H][IMG_W];
static comp_info_t s_comp[MAX_LABELS + 1];
static vec2i16_t   s_contour[MAX_CONTOUR];
static vec2i16_t   s_hull[MAX_HULL];
static uint16      s_contour_len;
static uint16      s_hull_len;

/* ================================================================
 *  二值化
 * ================================================================ */
void image_binary(uint8 *image, uint16 width, uint16 height, uint8 threshold) {
    uint32 total = (uint32)width * height;
    for (uint32 i = 0; i < total; ++i) {
        image[i] = (image[i] >= threshold) ? 255 : 0;
    }
}

/* ================================================================
 *  辅助
 * ================================================================ */
static inline float dist(int16 x1, int16 y1, int16 x2, int16 y2) {
    float dx = (float)(x1 - x2), dy = (float)(y1 - y2);
    return sqrtf(dx * dx + dy * dy);
}
static inline int32 cross(vec2i16_t o, vec2i16_t a, vec2i16_t b) {
    return (int32)(a.x - o.x) * (b.y - o.y) - (int32)(a.y - o.y) * (b.x - o.x);
}
static inline float axis_ratio(const comp_info_t *c) {
    float a = (float)c->area;
    float cx = (float)c->sum_x / a, cy = (float)c->sum_y / a;
    float uxx = (float)c->sum_xx / a - cx * cx;
    float uyy = (float)c->sum_yy / a - cy * cy;
    float uxy = (float)c->sum_xy / a - cx * cy;
    float trace = uxx + uyy, det = uxx * uyy - uxy * uxy;
    float disc = trace * trace - 4.0f * det;
    if (disc < 0.0f) disc = 0.0f;
    float sd = sqrtf(disc);
    float l1 = (trace + sd) * 0.5f, l2 = (trace - sd) * 0.5f;
    if (l1 < 1.0f) l1 = 1.0f; if (l2 < 1.0f) l2 = 1.0f;
    return sqrtf(l2 / l1);
}
static inline bool in_mask(int16 x, int16 y) {
    return (x >= TARGET_MASK_X_MIN && x <= TARGET_MASK_X_MAX &&
            y >= TARGET_MASK_Y_MIN && y <= TARGET_MASK_Y_MAX);
}
static inline bool in_excl(const excl_region_t *r, int16 x, int16 y) {
    return r->is_valid && x >= r->xmin && x <= r->xmax && y >= r->ymin && y <= r->ymax;
}
static void build_excl(const comp_info_t *c, excl_region_t *r) {
    r->xmin = (int16)(c->bbox_xmin > V_EXCLUDE_MARGIN ? c->bbox_xmin - V_EXCLUDE_MARGIN : 0);
    r->ymin = (int16)(c->bbox_ymin > V_EXCLUDE_MARGIN ? c->bbox_ymin - V_EXCLUDE_MARGIN : 0);
    r->xmax = (int16)(c->bbox_xmax + V_EXCLUDE_MARGIN < IMG_W ? c->bbox_xmax + V_EXCLUDE_MARGIN : IMG_W - 1);
    r->ymax = (int16)(c->bbox_ymax + V_EXCLUDE_MARGIN < IMG_H ? c->bbox_ymax + V_EXCLUDE_MARGIN : IMG_H - 1);
    r->is_valid = true;
}
static void filter_circles(detect_result_t *r, const excl_region_t *ex) {
    uint16 w = 0;
    for (uint16 i = 0; i < r->circle_count; ++i) {
        vec2i16_t c = r->circles[i];
        if (!in_excl(ex, c.x, c.y)) r->circles[w++] = c;
    }
    r->circle_count = w;
}
static void append_circle(detect_result_t *r, const comp_info_t *c, const excl_region_t *ex) {
    int16 cx = (int16)(c->sum_x / c->area), cy = (int16)(c->sum_y / c->area);
    if (in_mask(cx, cy) || in_excl(ex, cx, cy)) return;
    if (r->circle_count < MAX_LABELS)
        r->circles[r->circle_count++] = (vec2i16_t){cx, cy};
}

/* ================================================================
 *  并查集 (按秩合并)
 * ================================================================ */
static void uf_init(uf_t *uf) {
    for (uint16 i = 0; i <= MAX_LABELS; i++) { uf->parent[i] = (uint8)i; uf->rank[i] = 0; }
}
static uint8 uf_find(uf_t *uf, uint8 x) {
    uint8 r = x; while (uf->parent[r] != r) r = uf->parent[r];
    while (uf->parent[x] != r) { uint8 n = uf->parent[x]; uf->parent[x] = r; x = n; }
    return r;
}
static void uf_union(uf_t *uf, uint8 a, uint8 b) {
    uint8 ra = uf_find(uf, a), rb = uf_find(uf, b);
    if (ra == rb) return;
    if (uf->rank[ra] < uf->rank[rb])      { uf->parent[ra] = rb; }
    else if (uf->rank[ra] > uf->rank[rb]) { uf->parent[rb] = ra; }
    else { uf->parent[rb] = ra; uf->rank[ra]++; }
}
static void uf_flatten(uf_t *uf) {
    for (uint16 i = 1; i <= MAX_LABELS; i++) uf->parent[i] = uf_find(uf, (uint8)i);
}

/* ================================================================
 *  连通域标记
 * ================================================================ */
static uint16 label_components(detect_result_t *r, uint8 bin[IMG_H][IMG_W]) {
    uf_t uf; uf_init(&uf);
    uint16 next = 1; bool ovf = false;
    memset(s_label, 0, sizeof(s_label));
    for (int16 y = 0; y < IMG_H; y++) {
        for (int16 x = 0; x < IMG_W; x++) {
            if (bin[y][x] == 0) continue;
            uint8 nbr[4], nc = 0;
            if (x > 0 && y > 0 && s_label[y-1][x-1])          nbr[nc++] = s_label[y-1][x-1];
            if (y > 0 && s_label[y-1][x])                     nbr[nc++] = s_label[y-1][x];
            if (x < IMG_W-1 && y > 0 && s_label[y-1][x+1])   nbr[nc++] = s_label[y-1][x+1];
            if (x > 0 && s_label[y][x-1])                     nbr[nc++] = s_label[y][x-1];
            if (nc == 0) {
                if (next < MAX_LABELS) s_label[y][x] = next++;
                else ovf = true;
            } else {
                uint8 m = nbr[0]; for (uint8 k = 1; k < nc; k++) if (nbr[k] < m) m = nbr[k];
                s_label[y][x] = m;
                for (uint8 k = 0; k < nc; k++) if (nbr[k] != m) uf_union(&uf, m, nbr[k]);
            }
        }
    }
    uf_flatten(&uf);
    uint8 remap[MAX_LABELS + 1] = {0}; uint8 nl = 0;
    memset(&s_comp[1], 0, MAX_LABELS * sizeof(comp_info_t));
    for (uint16 i = 1; i <= MAX_LABELS; i++) {
        s_comp[i].bbox_xmin = IMG_W; s_comp[i].bbox_ymin = IMG_H;
        s_comp[i].bbox_xmax = -1;    s_comp[i].bbox_ymax = -1;
    }
    for (int16 y = 0; y < IMG_H; y++) {
        for (int16 x = 0; x < IMG_W; x++) {
            uint8 lb = s_label[y][x]; if (lb == 0) continue;
            uint8 rt = uf.parent[lb];
            if (remap[rt] == 0) { if (nl < MAX_LABELS) remap[rt] = ++nl; else continue; }
            uint8 nl2 = remap[rt]; s_label[y][x] = nl2;
            comp_info_t *c = &s_comp[nl2];
            c->area++; c->sum_x += x; c->sum_y += y;
            c->sum_xx += (uint32)x*x; c->sum_xy += (uint32)x*y; c->sum_yy += (uint32)y*y;
            if (x < c->bbox_xmin) c->bbox_xmin = x; if (x > c->bbox_xmax) c->bbox_xmax = x;
            if (y < c->bbox_ymin) c->bbox_ymin = y; if (y > c->bbox_ymax) c->bbox_ymax = y;
        }
    }
    for (uint16 i = 1; i <= nl; i++) s_comp[i].is_valid = (s_comp[i].area >= MIN_VALID_AREA);
    r->label_overflow = ovf; return nl;
}

/* ================================================================
 *  轮廓追踪
 * ================================================================ */
static const int8 s_dx[8] = {1, 1, 0, -1, -1, -1, 0, 1};
static const int8 s_dy[8] = {0, 1, 1, 1, 0, -1, -1, -1};
static inline int8 back_dir(int16 px, int16 py, int16 cx, int16 cy) {
    int16 dx = px - cx, dy = py - cy;
    if (dx == 1 && dy == 0)  return 0;  if (dx == 1 && dy == 1)  return 1;
    if (dx == 0 && dy == 1)  return 2;  if (dx == -1 && dy == 1) return 3;
    if (dx == -1 && dy == 0) return 4;  if (dx == -1 && dy == -1)return 5;
    if (dx == 0 && dy == -1) return 6;  return 7;
}
static uint16 trace_contour(uint8 label, vec2i16_t *out) {
    comp_info_t *c = &s_comp[label];
    int16 sx = -1, sy = -1; bool cl = true;
    for (int16 y = c->bbox_ymin; y <= c->bbox_ymax && sx < 0; y++) {
        for (int16 x = c->bbox_xmin; x <= c->bbox_xmax; x++) {
            if (s_label[y][x] == label && (!cl || x == 0 || s_label[y][x-1] != label))
                { sx = x; sy = y; break; }
        }
        if (y == c->bbox_ymax && sx < 0 && cl) { cl = false; y = c->bbox_ymin - 1; }
    }
    if (sx < 0) return 0;
    int16 cx = sx, cy = sy, px = (sx > 0) ? sx - 1 : 0, py = sy; uint16 n = 0;
    do {
        if (n >= MAX_CONTOUR) break;
        out[n].x = cx; out[n].y = cy; n++;
        int8 b = back_dir(px, py, cx, cy); bool ok = false;
        for (int8 k = 0; k < 8; k++) {
            int8 d = (int8)((b + 1 + k) & 7);
            int16 nx = cx + s_dx[d], ny = cy + s_dy[d];
            if (nx >= 0 && nx < IMG_W && ny >= 0 && ny < IMG_H && s_label[ny][nx] == label)
                { px = cx; py = cy; cx = nx; cy = ny; ok = true; break; }
        }
        if (!ok) break;
    } while (cx != sx || cy != sy);
    return n;
}

/* ================================================================
 *  凸包 (插入排序, 小数据集优化)
 * ================================================================ */
static void sort_pts(vec2i16_t *pts, uint16 n) {
    for (uint16 i = 1; i < n; i++) {
        vec2i16_t k = pts[i]; int16 j = (int16)i - 1;
        while (j >= 0 && (pts[j].x > k.x || (pts[j].x == k.x && pts[j].y > k.y)))
            { pts[j+1] = pts[j]; j--; }
        pts[j+1] = k;
    }
}
static uint16 dedup(vec2i16_t *pts, uint16 n) {
    if (n <= 1) return n; uint16 j = 0;
    for (uint16 i = 1; i < n; i++) if (pts[i].x != pts[j].x || pts[i].y != pts[j].y) pts[++j] = pts[i];
    return j + 1;
}
static void convex_hull(const vec2i16_t *in, uint16 n, vec2i16_t *out, uint16 *out_n) {
    if (n < 3) { if (n) memcpy(out, in, n * sizeof(vec2i16_t)); *out_n = n; return; }
    vec2i16_t buf[MAX_CONTOUR]; uint16 m = n;
    memcpy(buf, in, m * sizeof(vec2i16_t)); sort_pts(buf, m); m = dedup(buf, m);
    if (m < 3) { memcpy(out, buf, m * sizeof(vec2i16_t)); *out_n = m; return; }
    uint16 k = 0;
    for (uint16 i = 0; i < m; i++) {
        while (k >= 2 && cross(out[k-2], out[k-1], buf[i]) <= 0) k--;
        out[k++] = buf[i];
    }
    uint16 t = k + 1;
    for (int16 i = (int16)m - 2; i >= 0; i--) {
        while (k >= t && cross(out[k-2], out[k-1], buf[i]) <= 0) k--;
        out[k++] = buf[i];
    }
    *out_n = (k > 1 && out[0].x == out[k-1].x && out[0].y == out[k-1].y) ? k - 1 : k;
}

/* ================================================================
 *  形状判别
 * ================================================================ */
static float perimeter(vec2i16_t *pts, uint16 n) {
    float p = 0.0f; for (uint16 i = 0; i < n; i++) {
        uint16 j = (i+1)%n; p += dist(pts[i].x, pts[i].y, pts[j].x, pts[j].y);
    }
    return p;
}
static bool detect_circle(comp_info_t *c) {
    return (c->area <= CIRCLE_AREA_MAX
            && axis_ratio(c) >= CIRCLE_AXIS_RATIO);
}
static float poly_area(vec2i16_t *pts, uint16 n) {
    if (n < 3) return 0; int32 a = 0;
    for (uint16 i = 0; i < n; i++) { uint16 j = (i+1)%n; a += pts[i].x*pts[j].y - pts[j].x*pts[i].y; }
    return fabsf((float)a) * 0.5f;
}
static bool detect_v_shape(uint16 label, float *roundness) {
    comp_info_t *c = &s_comp[label];
    if (c->area < V_AREA_MIN || c->area > V_AREA_MAX) return false;
    if (axis_ratio(c) < V_AXIS_RATIO_MIN) return false;
    s_contour_len = trace_contour((uint8)label, s_contour);
    if (s_contour_len < 3) return false;
    convex_hull(s_contour, s_contour_len, s_hull, &s_hull_len);
    if (s_hull_len < V_HULL_PTS_MIN || s_hull_len > V_HULL_PTS_MAX) return false;
    float ca = poly_area(s_contour, s_contour_len), pm = perimeter(s_contour, s_contour_len);
    *roundness = (pm > 0.001f) ? (12.56637f * ca) / (pm * pm) : 0.0f;
    return (*roundness <= V_ROUNDNESS_MAX);
}

/* ================================================================
 *  V 方向 — 凸包边中点沿法向搜索最深内点
 * ================================================================ */
static void v_direction(vec2i16_t *hp, uint16 hn, int16 cx, int16 cy,
    int16 bx0, int16 bx1, int16 by0, int16 by1, float *dx, float *dy) {
    *dx = 0; *dy = 0;
    if (hn < 2) return;
    float best_mx = 0, best_my = 0;
    int16 best_d = 0;
    for (uint16 i = 0; i < hn; i++) {
        uint16 j = (i + 1) % hn;
        float mx = (float)(hp[i].x + hp[j].x) * 0.5f;
        float my = (float)(hp[i].y + hp[j].y) * 0.5f;
        float ex = (float)(hp[j].x - hp[i].x), ey = (float)(hp[j].y - hp[i].y);
        float el = sqrtf(ex*ex + ey*ey); if (el < 0.001f) continue;
        float nx = -ey / el, ny = ex / el;
        for (int16 d = 1; d <= V_DIR_SEARCH_DEPTH; d++) {
            bool hit = false;
            for (int sign = -1; sign <= 1; sign += 2) {
                int16 px = (int16)(mx + sign * d * nx + 0.5f);
                int16 py = (int16)(my + sign * d * ny + 0.5f);
                if (px >= bx0 && px <= bx1 && py >= by0 && py <= by1) {
                    if (s_label[py][px] == s_label[cy][cx]) {
                        if (d > best_d) { best_d = d; best_mx = mx; best_my = my; }
                        hit = true; break;
                    }
                }
            }
            if (!hit) break;
        }
    }
    if (best_d > 0) {
        float dir_x = (float)cx - best_mx, dir_y = (float)cy - best_my;
        float len = sqrtf(dir_x*dir_x + dir_y*dir_y);
        if (len > 0.001f) { *dx = dir_x / len; *dy = dir_y / len; }
    } else {
        float sum_x = 0, sum_y = 0;
        for (uint16 i = 0; i < hn; i++) { sum_x += hp[i].x; sum_y += hp[i].y; }
        float dx2 = (float)cx - sum_x/hn, dy2 = (float)cy - sum_y/hn;
        float l2 = sqrtf(dx2*dx2 + dy2*dy2);
        if (l2 > 0.001f) { *dx = dx2 / l2; *dy = dy2 / l2; }
    }
}

/* ================================================================
 *  组件排序 (按面积降序)
 * ================================================================ */
static uint16 sort_by_area(uint16 n, uint16 *idx) {
    uint16 cnt = 0;
    for (uint16 i = 1; i <= n; i++) if (s_comp[i].is_valid) idx[cnt++] = i;
    for (uint16 i = 1; i < cnt; i++) {
        uint16 k = idx[i]; int16 j = (int16)i - 1;
        while (j >= 0 && s_comp[idx[j]].area < s_comp[k].area) { idx[j+1] = idx[j]; j--; }
        idx[j+1] = k;
    }
    return cnt;
}

/* ================================================================
 *  主检测
 * ================================================================ */
detect_result_t image_detect(uint8 bin[IMG_H][IMG_W]) {
    detect_result_t r = {0};
    excl_region_t vex = {0};
    uint16 nl = label_components(&r, bin);
    if (nl == 0) return r;
    uint16 idx[MAX_LABELS]; uint16 cnt = sort_by_area(nl, idx);
    for (uint16 i = 0; i < cnt; i++) {
        uint16 lb = idx[i]; comp_info_t *c = &s_comp[lb];
        if (r.v_found) {
            if (detect_circle(c)) append_circle(&r, c, &vex);
            continue;
        }
        float rnd;
        if (detect_v_shape(lb, &rnd)) {
            r.v_found = true;
            float ar = axis_ratio(c);
            float conf = (1.0f - rnd / V_ROUNDNESS_MAX) * 0.7f
                       + (ar >= V_AXIS_RATIO_MIN ? ar * 0.3f : 0.0f);
            if (conf > 1.0f) conf = 1.0f; if (conf < 0.0f) conf = 0.0f;
            r.v_confidence = conf;
            r.v_center_px = (float)(c->sum_x / c->area);
            r.v_center_py = (float)(c->sum_y / c->area);
            build_excl(c, &vex); filter_circles(&r, &vex);
            v_direction(s_hull, s_hull_len, (int16)r.v_center_px, (int16)r.v_center_py,
                        c->bbox_xmin, c->bbox_xmax, c->bbox_ymin, c->bbox_ymax,
                        &r.v_dir_px, &r.v_dir_py);
        } else if (detect_circle(c)) {
            append_circle(&r, c, &vex);
        }
    }
    return r;
}

/* ================================================================
 *  像素 → cam 系视线向量 (鱼眼模型)
 * ================================================================ */
void detect_pixel_to_ray(float px, float py, float *rx, float *ry) {
    float r = sqrtf(px * px + py * py);
    if (r < 1e-6f) { *rx = 0.0f; *ry = 0.0f; return; }
    float rad     = CAM_K_DEG_PER_PIX * r * (M_PI_F / 180.0f);
    float sin_ang = sinf(rad);
    float inv_r   = 1.0f / r;
    *rx =  sin_ang * py * inv_r;
    *ry = -sin_ang * px * inv_r;
}
