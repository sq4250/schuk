#include "image.h"
#include <string.h>
#include <math.h>

typedef struct {
    uint32 sum_x, sum_y, sum_xx, sum_xy, sum_yy;
    int16 bbox_xmin, bbox_ymin, bbox_xmax, bbox_ymax;
    uint16 area;
    bool is_valid;
} comp_info_t;

static uint8 label_img[IMG_H][IMG_W];
static comp_info_t components[MAX_LABELS + 1];
vec2i16_t g_contour[MAX_CONTOUR];
uint16 g_contour_len;
vec2i16_t g_hull[MAX_HULL];
uint16 g_hull_len;

typedef struct {
    uint8 parent[MAX_LABELS + 1];
    uint8 rank[MAX_LABELS + 1];
} union_find_t;

typedef struct {
    int16 xmin, ymin, xmax, ymax;
    bool is_valid;
} excl_region_t;

/* ================================================================
 *  二值化 (LUT)
 * ================================================================ */

void image_binary(uint8 *image, uint16 width, uint16 height, uint8 threshold) {
    uint8 lut[256];
    for (uint16 i = 0; i < threshold; i++) lut[i] = 0;
    for (uint16 i = threshold; i < 256; i++) lut[i] = 255;

    uint32 total = (uint32)width * height;
    for (uint32 i = 0; i < total; ++i) {
        image[i] = lut[image[i]];
    }
}

/* ================================================================
 *  辅助函数
 * ================================================================ */

static inline float distance(int16 x1, int16 y1, int16 x2, int16 y2) {
    float dx = (float)(x1 - x2);
    float dy = (float)(y1 - y2);
    return sqrtf(dx * dx + dy * dy);
}

static inline int32 cross_product(vec2i16_t o, vec2i16_t a, vec2i16_t b) {
    return (int32)(a.pixel_x - o.pixel_x) * (b.pixel_y - o.pixel_y) - (int32)(a.pixel_y - o.pixel_y) * (b.pixel_x - o.pixel_x);
}

static inline float axis_ratio(const comp_info_t *c) {
    float area = (float)c->area;
    float cx = (float)c->sum_x / area;
    float cy = (float)c->sum_y / area;

    float uxx = (float)c->sum_xx / area - cx * cx;
    float uyy = (float)c->sum_yy / area - cy * cy;
    float uxy = (float)c->sum_xy / area - cx * cy;

    float trace = uxx + uyy;
    float det = uxx * uyy - uxy * uxy;
    float disc = trace * trace - 4.0f * det;
    if (disc < 0.0f) disc = 0.0f;

    float sd = sqrtf(disc);
    float l1 = (trace + sd) * 0.5f;
    float l2 = (trace - sd) * 0.5f;
    if (l1 < 1.0f) l1 = 1.0f;
    if (l2 < 1.0f) l2 = 1.0f;
    return sqrtf(l2 / l1);
}

static inline bool in_target_mask(int16 x, int16 y) {
    return (x >= TARGET_MASK_X_MIN && x <= TARGET_MASK_X_MAX &&
            y >= TARGET_MASK_Y_MIN && y <= TARGET_MASK_Y_MAX);
}

static inline bool in_exclusion(const excl_region_t *r, int16 x, int16 y) {
    return r->is_valid && x >= r->xmin && x <= r->xmax && y >= r->ymin && y <= r->ymax;
}

static void build_exclusion(const comp_info_t *c, excl_region_t *r) {
    r->xmin = (c->bbox_xmin > V_EXCLUDE_MARGIN) ? (int16)(c->bbox_xmin - V_EXCLUDE_MARGIN) : 0;
    r->ymin = (c->bbox_ymin > V_EXCLUDE_MARGIN) ? (int16)(c->bbox_ymin - V_EXCLUDE_MARGIN) : 0;
    r->xmax = (c->bbox_xmax + V_EXCLUDE_MARGIN < IMG_W) ? (int16)(c->bbox_xmax + V_EXCLUDE_MARGIN) : (IMG_W - 1);
    r->ymax = (c->bbox_ymax + V_EXCLUDE_MARGIN < IMG_H) ? (int16)(c->bbox_ymax + V_EXCLUDE_MARGIN) : (IMG_H - 1);
    r->is_valid = true;
}

static void filter_circles(detection_result_t *res, const excl_region_t *r) {
    uint16 w = 0;
    for (uint16 i = 0; i < res->circle_count; ++i) {
        vec2i16_t c = res->circles[i];
        if (!in_exclusion(r, c.pixel_x, c.pixel_y)) res->circles[w++] = c;
    }
    res->circle_count = w;
}

static void append_circle(detection_result_t *res, const comp_info_t *c, const excl_region_t *r) {
    int16 cx = (int16)(c->sum_x / c->area);
    int16 cy = (int16)(c->sum_y / c->area);
    if (in_target_mask(cx, cy) || in_exclusion(r, cx, cy)) return;
    if (res->circle_count < MAX_LABELS) {
        res->circles[res->circle_count++] = (vec2i16_t){cx, cy};
    }
}

/* ================================================================
 *  并查集
 * ================================================================ */

static void uf_init(union_find_t *uf) {
    for (uint16 i = 0; i <= MAX_LABELS; i++) {
        uf->parent[i] = (uint8)i;
        uf->rank[i] = 0;
    }
}

static uint8 uf_find(union_find_t *uf, uint8 x) {
    uint8 r = x;
    while (uf->parent[r] != r) r = uf->parent[r];
    while (uf->parent[x] != r) {
        uint8 n = uf->parent[x];
        uf->parent[x] = r;
        x = n;
    }
    return r;
}

static void uf_union(union_find_t *uf, uint8 a, uint8 b) {
    uint8 ra = uf_find(uf, a), rb = uf_find(uf, b);
    if (ra == rb) return;
    if (uf->rank[ra] < uf->rank[rb]) { uf->parent[ra] = rb; }
    else if (uf->rank[ra] > uf->rank[rb]) { uf->parent[rb] = ra; }
    else { uf->parent[rb] = ra; uf->rank[ra]++; }
}

static void uf_flatten(union_find_t *uf) {
    for (uint16 i = 1; i <= MAX_LABELS; i++) {
        uf->parent[i] = uf_find(uf, (uint8)i);
    }
}

/* ================================================================
 *  连通域标记
 * ================================================================ */

static uint16 label_components(detection_result_t *res, uint8 bin[IMG_H][IMG_W]) {
    union_find_t uf;
    uf_init(&uf);

    uint16 next = 1;
    bool ovf = false;
    memset(label_img, 0, sizeof(label_img));

    for (int16 y = 0; y < IMG_H; y++) {
        for (int16 x = 0; x < IMG_W; x++) {
            if (bin[y][x] == 0) continue;

            uint8 nbr[4], nc = 0;
            if (x > 0 && y > 0 && label_img[y-1][x-1]) nbr[nc++] = label_img[y-1][x-1];
            if (y > 0 && label_img[y-1][x])       nbr[nc++] = label_img[y-1][x];
            if (x < IMG_W-1 && y > 0 && label_img[y-1][x+1]) nbr[nc++] = label_img[y-1][x+1];
            if (x > 0 && label_img[y][x-1])        nbr[nc++] = label_img[y][x-1];

            if (nc == 0) {
                if (next < MAX_LABELS) label_img[y][x] = next++;
                else ovf = true;
            } else {
                uint8 m = nbr[0];
                for (uint8 k = 1; k < nc; k++) if (nbr[k] < m) m = nbr[k];
                label_img[y][x] = m;
                for (uint8 k = 0; k < nc; k++) if (nbr[k] != m) uf_union(&uf, m, nbr[k]);
            }
        }
    }

    uf_flatten(&uf);

    uint8 remap[MAX_LABELS + 1];
    uint8 new_label = 0;
    memset(remap, 0, sizeof(remap));

    for (uint16 i = 1; i <= MAX_LABELS; i++) {
        components[i] = (comp_info_t){0};
        components[i].bbox_xmin = IMG_W;
        components[i].bbox_ymin = IMG_H;
        components[i].bbox_xmax = -1;
        components[i].bbox_ymax = -1;
    }

    for (int16 y = 0; y < IMG_H; y++) {
        for (int16 x = 0; x < IMG_W; x++) {
            uint8 lbl = label_img[y][x];
            if (lbl == 0) continue;

            uint8 rt = uf.parent[lbl];
            if (remap[rt] == 0) {
                if (new_label < MAX_LABELS) remap[rt] = ++new_label;
                else continue;
            }
            uint8 nl = remap[rt];
            label_img[y][x] = nl;

            comp_info_t *c = &components[nl];
            c->area++;
            c->sum_x  += x;  c->sum_y  += y;
            c->sum_xx += (uint32)x*x; c->sum_xy += (uint32)x*y; c->sum_yy += (uint32)y*y;
            if (x < c->bbox_xmin) c->bbox_xmin = x;
            if (x > c->bbox_xmax) c->bbox_xmax = x;
            if (y < c->bbox_ymin) c->bbox_ymin = y;
            if (y > c->bbox_ymax) c->bbox_ymax = y;
        }
    }

    for (uint16 i = 1; i <= new_label; i++) {
        components[i].is_valid = (components[i].area >= MIN_VALID_AREA);
    }

    res->label_overflow = ovf;
    return new_label;
}

/* ================================================================
 *  轮廓追踪
 * ================================================================ */

static const int8 dx8[8] = {1, 1, 0, -1, -1, -1, 0, 1};
static const int8 dy8[8] = {0, 1, 1, 1, 0, -1, -1, -1};

static inline int8 back_dir(int16 px, int16 py, int16 cx, int16 cy) {
    int16 dx = px - cx, dy = py - cy;
    if (dx == 1 && dy == 0)  return 0;
    if (dx == 1 && dy == 1)  return 1;
    if (dx == 0 && dy == 1)  return 2;
    if (dx == -1 && dy == 1) return 3;
    if (dx == -1 && dy == 0) return 4;
    if (dx == -1 && dy == -1) return 5;
    if (dx == 0 && dy == -1) return 6;
    return 7;
}

static uint16 trace_contour(uint8 label, vec2i16_t *out) {
    comp_info_t *c = &components[label];
    int16 sx = -1, sy = -1;
    bool cl = true;

    for (int16 y = c->bbox_ymin; y <= c->bbox_ymax && sx < 0; y++) {
        for (int16 x = c->bbox_xmin; x <= c->bbox_xmax; x++) {
            if (label_img[y][x] == label && (!cl || x == 0 || label_img[y][x-1] != label)) {
                sx = x; sy = y; break;
            }
        }
        if (y == c->bbox_ymax && sx < 0 && cl) { cl = false; y = c->bbox_ymin - 1; }
    }
    if (sx < 0) return 0;

    int16 cx = sx, cy = sy, px = (sx > 0) ? sx - 1 : 0, py = sy;
    uint16 n = 0;

    do {
        if (n >= MAX_CONTOUR) break;
        out[n].pixel_x = cx; out[n].pixel_y = cy; n++;
        int8 b = back_dir(px, py, cx, cy);
        bool ok = false;
        for (int8 k = 0; k < 8; k++) {
            int8 d = (b + 1 + k) & 7;
            int16 nx = cx + dx8[d], ny = cy + dy8[d];
            if (nx >= 0 && nx < IMG_W && ny >= 0 && ny < IMG_H && label_img[ny][nx] == label) {
                px = cx; py = cy; cx = nx; cy = ny; ok = true; break;
            }
        }
        if (!ok) break;
    } while (cx != sx || cy != sy);
    return n;
}

/* ================================================================
 *  凸包
 * ================================================================ */

static void insertion_sort(vec2i16_t *pts, uint16 n) {
    for (uint16 i = 1; i < n; i++) {
        vec2i16_t k = pts[i];
        int16 j = (int16)i - 1;
        while (j >= 0 && (pts[j].pixel_x > k.pixel_x || (pts[j].pixel_x == k.pixel_x && pts[j].pixel_y > k.pixel_y))) {
            pts[j+1] = pts[j]; j--;
        }
        pts[j+1] = k;
    }
}

static uint16 dedup(vec2i16_t *pts, uint16 n) {
    if (n <= 1) return n;
    uint16 j = 0;
    for (uint16 i = 1; i < n; i++) if (pts[i].pixel_x != pts[j].pixel_x || pts[i].pixel_y != pts[j].pixel_y) pts[++j] = pts[i];
    return j + 1;
}

static void convex_hull(vec2i16_t *pts, uint16 n, vec2i16_t *out, uint16 *out_n) {
    if (n < 3) { if (n) memcpy(out, pts, n * sizeof(vec2i16_t)); *out_n = n; return; }

    static vec2i16_t sorted[MAX_CONTOUR];
    uint16 m = n;
    memcpy(sorted, pts, m * sizeof(vec2i16_t));
    insertion_sort(sorted, m);
    m = dedup(sorted, m);
    if (m < 3) { memcpy(out, sorted, m * sizeof(vec2i16_t)); *out_n = m; return; }

    uint16 k = 0;
    for (uint16 i = 0; i < m; i++) {
        while (k >= 2 && cross_product(out[k-2], out[k-1], sorted[i]) <= 0) k--;
        out[k++] = sorted[i];
    }
    uint16 t = k + 1;
    for (int16 i = (int16)m - 2; i >= 0; i--) {
        while (k >= t && cross_product(out[k-2], out[k-1], sorted[i]) <= 0) k--;
        out[k++] = sorted[i];
    }

    *out_n = (k > 1 && out[0].pixel_x == out[k-1].pixel_x && out[0].pixel_y == out[k-1].pixel_y) ? k - 1 : k;
}

/* ================================================================
 *  形状判别
 * ================================================================ */

static float perimeter(vec2i16_t *pts, uint16 n) {
    float p = 0.0f;
    for (uint16 i = 0; i < n - 1; i++) p += distance(pts[i].pixel_x, pts[i].pixel_y, pts[i+1].pixel_x, pts[i+1].pixel_y);
    if (n > 0) p += distance(pts[n-1].pixel_x, pts[n-1].pixel_y, pts[0].pixel_x, pts[0].pixel_y);
    return p;
}

static bool detect_circle(comp_info_t *c) {
    return (c->area >= CIRCLE_AREA_MIN && c->area <= CIRCLE_AREA_MAX &&
            axis_ratio(c) >= CIRCLE_AXIS_RATIO);
}

static float poly_area(vec2i16_t *pts, uint16 n) {
    if (n < 3) return 0;
    int32 a = 0;
    for (uint16 i = 0; i < n; i++) {
        uint16 j = (i + 1) % n;
        a += pts[i].pixel_x * pts[j].pixel_y - pts[j].pixel_x * pts[i].pixel_y;
    }
    return fabsf((float)a) * 0.5f;
}

static bool detect_v_shape(uint16 label, float *roundness) {
    comp_info_t *c = &components[label];
    if (c->area < V_AREA_MIN || c->area > V_AREA_MAX) return false;
    if (axis_ratio(c) < V_AXIS_RATIO_MIN) return false;

    g_contour_len = trace_contour((uint8)label, g_contour);
    if (g_contour_len < 3) return false;

    convex_hull(g_contour, g_contour_len, g_hull, &g_hull_len);
    if (g_hull_len < V_HULL_PTS_MIN || g_hull_len > V_HULL_PTS_MAX) return false;

    float ca = poly_area(g_contour, g_contour_len);
    float pm = perimeter(g_contour, g_contour_len);
    *roundness = (pm > 0.001f) ? (12.56637f * ca) / (pm * pm) : 0.0f;
    return (*roundness <= V_ROUNDNESS_MAX);
}

/* ================================================================
 *  V形方向 — 凸包-凹包对比法
 *
 *  凸包每条边, 沿轮廓找最大凹陷深度。最深边 = V开口,
 *  其指向凸包内侧的法向量 = 尖端方向。
 * ================================================================ */
static void v_direction(
    vec2i16_t *hp, uint16 hn, int16 cx, int16 cy,
    int16 bx0, int16 bx1, int16 by0, int16 by1, float *dx, float *dy)
{
    *dx = 0; *dy = 0;
    if (hn < 3 || g_contour_len < 6) return;

    uint16 cn = g_contour_len;

    /* 凸包顶点 → 轮廓索引 */
    uint16 h2c[V_HULL_PTS_MAX];
    for (uint16 i = 0; i < hn; i++) {
        h2c[i] = 0xFFFF;
        for (uint16 j = 0; j < cn; j++) {
            if (g_contour[j].pixel_x == hp[i].pixel_x && g_contour[j].pixel_y == hp[i].pixel_y)
                { h2c[i] = j; break; }
        }
    }

    float best_depth = -1.0f;
    float best_nx = 0, best_ny = 0;

    for (uint16 ei = 0; ei < hn; ei++) {
        uint16 ea = ei, eb = (ei + 1 < hn) ? (uint16)(ei + 1) : 0;
        uint16 cs = h2c[ea], ce = h2c[eb];
        if (cs == 0xFFFF || ce == 0xFFFF || cs == ce) continue;

        /* 轮廓最短路径方向 */
        uint16 fw = (ce >= cs) ? (uint16)(ce - cs) : (uint16)(ce + cn - cs);
        uint16 bw = (cs >= ce) ? (uint16)(cs - ce) : (uint16)(cs + cn - ce);
        bool go_fwd = (fw <= bw);

        /* 边向量 & 内法向 (顺时针凸包内侧=右法向=-dy,dx) */
        int16 hx = hp[ea].pixel_x, hy = hp[ea].pixel_y;
        int32 ex = (int32)hp[eb].pixel_x - hx, ey = (int32)hp[eb].pixel_y - hy;
        i64 el2 = (i64)ex*ex + (i64)ey*ey;
        if (el2 == 0) continue;

        float nl = sqrtf((float)(ey*ey + ex*ex));
        float nx = -(float)ey / nl, ny = (float)ex / nl;

        /* 沿轮廓走到离边最远的点 → 凹陷深度² */
        float max_d2 = 0;
        uint16 j = cs;
        while (1) {
            if (j != cs && j != ce) {
                int32 c = (int32)(g_contour[j].pixel_x - hx)*ey - (int32)(g_contour[j].pixel_y - hy)*ex;
                float d2 = (float)((i64)c*c) / (float)el2;
                if (d2 > max_d2) max_d2 = d2;
            }
            if (j == ce) break;
            if (go_fwd) j = (j + 1 < cn) ? (uint16)(j + 1) : 0;
            else        j = (j == 0) ? (uint16)(cn - 1) : (uint16)(j - 1);
        }

        float depth = sqrtf(max_d2);
        if (depth > best_depth) { best_depth = depth; best_nx = nx; best_ny = ny; }
    }

    *dx = best_nx;
    *dy = best_ny;
}

/* ================================================================
 *  组件排序
 * ================================================================ */

static uint16 sort_by_area(uint16 n, uint16 *idx) {
    uint16 cnt = 0;
    for (uint16 i = 1; i <= n; i++) if (components[i].is_valid) idx[cnt++] = i;
    for (uint16 i = 1; i < cnt; i++) {
        uint16 k = idx[i]; int16 j = (int16)i - 1;
        while (j >= 0 && components[idx[j]].area < components[k].area) { idx[j+1] = idx[j]; j--; }
        idx[j+1] = k;
    }
    return cnt;
}

/* ================================================================
 *  主检测
 * ================================================================ */

detection_result_t image_detect(uint8 bin[IMG_H][IMG_W]) {
    detection_result_t r = {0};
    excl_region_t vex = {0};

    uint16 nl = label_components(&r, bin);
    if (nl == 0) return r;

    uint16 idx[MAX_LABELS];
    uint16 cnt = sort_by_area(nl, idx);

    for (uint16 i = 0; i < cnt; i++) {
        uint16 lb = idx[i];
        comp_info_t *c = &components[lb];

        if (r.v_found) {
            if (detect_circle(c)) append_circle(&r, c, &vex);
            continue;
        }

        float rnd;
        if (detect_v_shape(lb, &rnd)) {
            r.v_found = true;
            r.v_center_pixel_x = (int16)(c->sum_x / c->area);
            r.v_center_pixel_y = (int16)(c->sum_y / c->area);
            build_exclusion(c, &vex);
            filter_circles(&r, &vex);
            v_direction(g_hull, g_hull_len, r.v_center_pixel_x, r.v_center_pixel_y,
                        c->bbox_xmin, c->bbox_xmax, c->bbox_ymin, c->bbox_ymax,
                        &r.v_dir_pixel_x, &r.v_dir_pixel_y);
        } else if (detect_circle(c)) {
            append_circle(&r, c, &vex);
        }
    }
    return r;
}
