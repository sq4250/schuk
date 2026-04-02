/**
 * @file marker_detection.c
 * @brief V形与圆形标志检测（优化版）
 *
 * 适配带FPU的MCU（TC264、CYT4BB7等）
 *
 * 优化内容：
 * 1. 连通域：并查集按秩合并 + 全局路径压缩
 * 2. 轮廓追踪：查表法优化方向计算
 * 3. 凸包：小数据集使用插入排序
 */

#include "marker_detection.h"
#include <string.h>
#include <math.h>
#include <stdio.h>

#define V_DIR_SEARCH_DEPTH  50

/* ============================ 内部数据结构 ============================ */

typedef struct {
    uint8_t parent[MAX_LABELS + 1];
    uint8_t rank[MAX_LABELS + 1];
} union_find_t;

/* ============================ 全局缓冲区 ============================ */

static uint8_t g_label_img[IMG_H][IMG_W];
static component_info_t g_components[MAX_LABELS + 1];
static marker_point_t g_contour[MAX_CONTOUR];
static marker_point_t g_hull[MAX_HULL];
static uint16_t g_contour_len;
static uint16_t g_hull_len;

/* ============================ 辅助函数 ============================ */

static inline float distance(int16_t x1, int16_t y1, int16_t x2, int16_t y2) {
    float dx = (float)(x1 - x2);
    float dy = (float)(y1 - y2);
    return sqrtf(dx * dx + dy * dy);
}

static inline int32_t cross_product(marker_point_t o, marker_point_t a, marker_point_t b) {
    return (int32_t)(a.x - o.x) * (b.y - o.y) - (int32_t)(a.y - o.y) * (b.x - o.x);
}

static inline float compute_axis_ratio(const component_info_t *c) {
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
    
    float sqrt_disc = sqrtf(disc);
    float lambda1 = (trace + sqrt_disc) * 0.5f;
    float lambda2 = (trace - sqrt_disc) * 0.5f;
    
    if (lambda1 < 1.0f) lambda1 = 1.0f;
    if (lambda2 < 1.0f) lambda2 = 1.0f;
    
    return sqrtf(lambda2 / lambda1);
}

/* ============================ 并查集（按秩合并优化） ============================ */

static void union_find_init(union_find_t *uf) {
    for (uint16_t i = 0; i <= MAX_LABELS; i++) {
        uf->parent[i] = (uint8_t)i;
        uf->rank[i] = 0;
    }
}

static uint8_t union_find_find(union_find_t *uf, uint8_t x) {
    uint8_t root = x;
    while (uf->parent[root] != root) {
        root = uf->parent[root];
    }
    while (uf->parent[x] != root) {
        uint8_t next = uf->parent[x];
        uf->parent[x] = root;
        x = next;
    }
    return root;
}

static void union_find_union(union_find_t *uf, uint8_t a, uint8_t b) {
    uint8_t ra = union_find_find(uf, a);
    uint8_t rb = union_find_find(uf, b);
    if (ra == rb) return;

    if (uf->rank[ra] < uf->rank[rb]) {
        uf->parent[ra] = rb;
    } else if (uf->rank[ra] > uf->rank[rb]) {
        uf->parent[rb] = ra;
    } else {
        uf->parent[rb] = ra;
        uf->rank[ra]++;
    }
}

static void union_find_flatten(union_find_t *uf) {
    for (uint16_t i = 1; i <= MAX_LABELS; i++) {
        uf->parent[i] = union_find_find(uf, (uint8_t)i);
    }
}

/* ============================ 连通组件标记（优化版） ============================ */

static uint16_t label_components(uint8_t binary_img[IMG_H][IMG_W], detection_result_t *res) {
    union_find_t uf;
    union_find_init(&uf);
    
    uint16_t next_label = 1;
    bool overflow = false;
    
    memset(g_label_img, 0, sizeof(g_label_img));
    
    for (int16_t y = 0; y < IMG_H; y++) {
        for (int16_t x = 0; x < IMG_W; x++) {
            if (binary_img[y][x] == 0) continue;
            
            uint8_t neighbors[4], cnt = 0;
            if (x > 0 && y > 0 && g_label_img[y-1][x-1]) neighbors[cnt++] = g_label_img[y-1][x-1];
            if (y > 0 && g_label_img[y-1][x]) neighbors[cnt++] = g_label_img[y-1][x];
            if (x < IMG_W-1 && y > 0 && g_label_img[y-1][x+1]) neighbors[cnt++] = g_label_img[y-1][x+1];
            if (x > 0 && g_label_img[y][x-1]) neighbors[cnt++] = g_label_img[y][x-1];
            
            if (cnt == 0) {
                if (next_label < MAX_LABELS) {
                    g_label_img[y][x] = next_label++;
                } else {
                    overflow = true;
                }
            } else {
                uint8_t min_label = neighbors[0];
                for (uint8_t i = 1; i < cnt; i++) {
                    if (neighbors[i] < min_label) min_label = neighbors[i];
                }
                g_label_img[y][x] = min_label;
                for (uint8_t i = 0; i < cnt; i++) {
                    if (neighbors[i] != min_label) union_find_union(&uf, min_label, neighbors[i]);
                }
            }
        }
    }
    
    union_find_flatten(&uf);

    static uint8_t remap[MAX_LABELS + 1];
    uint8_t new_label = 0;
    memset(remap, 0, sizeof(remap));

    memset(&g_components[1], 0, MAX_LABELS * sizeof(component_info_t));
    for (uint16_t i = 1; i <= MAX_LABELS; i++) {
        g_components[i].bbox_xmin = IMG_W;
        g_components[i].bbox_ymin = IMG_H;
        g_components[i].bbox_xmax = -1;
        g_components[i].bbox_ymax = -1;
    }
    
    for (int16_t y = 0; y < IMG_H; y++) {
        for (int16_t x = 0; x < IMG_W; x++) {
            uint8_t lbl = g_label_img[y][x];
            if (lbl == 0) continue;

            uint8_t root = uf.parent[lbl];
            if (remap[root] == 0) {
                if (new_label < MAX_LABELS) remap[root] = ++new_label;
                else continue;
            }
            uint8_t new_lbl = remap[root];
            g_label_img[y][x] = new_lbl;

            component_info_t *c = &g_components[new_lbl];
            c->area++;
            c->sum_x += x;
            c->sum_y += y;
            c->sum_xx += (uint32_t)x * x;
            c->sum_xy += (uint32_t)x * y;
            c->sum_yy += (uint32_t)y * y;
            if (x < c->bbox_xmin) c->bbox_xmin = x;
            if (x > c->bbox_xmax) c->bbox_xmax = x;
            if (y < c->bbox_ymin) c->bbox_ymin = y;
            if (y > c->bbox_ymax) c->bbox_ymax = y;
        }
    }

    for (uint16_t i = 1; i <= new_label; i++) {
        g_components[i].valid = (g_components[i].area >= MIN_VALID_AREA);
    }
    
    res->label_overflow = overflow;
    return new_label;
}

/* ============================ 轮廓追踪 ============================ */

static const int8_t dx8[8] = {1, 1, 0, -1, -1, -1, 0, 1};
static const int8_t dy8[8] = {0, 1, 1, 1, 0, -1, -1, -1};

static inline int8_t get_back_dir(int16_t cur_x, int16_t cur_y, int16_t prev_x, int16_t prev_y) {
    int16_t dx = prev_x - cur_x;
    int16_t dy = prev_y - cur_y;
    if (dx == 1 && dy == 0) return 0;
    if (dx == 1 && dy == 1) return 1;
    if (dx == 0 && dy == 1) return 2;
    if (dx == -1 && dy == 1) return 3;
    if (dx == -1 && dy == 0) return 4;
    if (dx == -1 && dy == -1) return 5;
    if (dx == 0 && dy == -1) return 6;
    return 7;
}

static uint16_t trace_contour(uint8_t label, marker_point_t *out_pts) {
    component_info_t *c = &g_components[label];
    int16_t start_x = -1, start_y = -1;
    bool check_left_edge = true;
    
    for (int16_t y = c->bbox_ymin; y <= c->bbox_ymax && start_x < 0; y++) {
        for (int16_t x = c->bbox_xmin; x <= c->bbox_xmax; x++) {
            if (g_label_img[y][x] == label) {
                if (!check_left_edge || x == 0 || g_label_img[y][x-1] != label) {
                    start_x = x;
                    start_y = y;
                    break;
                }
            }
        }
        if (y == c->bbox_ymax && start_x < 0 && check_left_edge) {
            check_left_edge = false;
            y = c->bbox_ymin - 1;
        }
    }
    
    if (start_x < 0) return 0;
    
    int16_t cur_x = start_x, cur_y = start_y;
    int16_t prev_x = (start_x > 0) ? start_x - 1 : 0;
    int16_t prev_y = start_y;
    uint16_t count = 0;
    
    do {
        if (count >= MAX_CONTOUR) break;
        out_pts[count].x = cur_x;
        out_pts[count].y = cur_y;
        count++;
        
        int8_t back_dir = get_back_dir(cur_x, cur_y, prev_x, prev_y);
        
        bool found = false;
        for (int8_t i = 0; i < 8; i++) {
            int8_t dir = (back_dir + 1 + i) & 7;
            int16_t nx = cur_x + dx8[dir];
            int16_t ny = cur_y + dy8[dir];
            
            if (nx >= 0 && nx < IMG_W && ny >= 0 && ny < IMG_H && g_label_img[ny][nx] == label) {
                prev_x = cur_x;
                prev_y = cur_y;
                cur_x = nx;
                cur_y = ny;
                found = true;
                break;
            }
        }
        if (!found) break;
    } while (cur_x != start_x || cur_y != start_y);
    
    return count;
}

/* ============================ 凸包 ============================ */

static void sort_points_insertion(marker_point_t *pts, uint16_t n) {
    for (uint16_t i = 1; i < n; i++) {
        marker_point_t key = pts[i];
        int16_t j = (int16_t)i - 1;
        
        while (j >= 0) {
            if (pts[j].x > key.x || (pts[j].x == key.x && pts[j].y > key.y)) {
                pts[j + 1] = pts[j];
                j--;
            } else {
                break;
            }
        }
        pts[j + 1] = key;
    }
}

static uint16_t remove_duplicate_points(marker_point_t *pts, uint16_t n) {
    if (n <= 1) return n;
    
    uint16_t j = 0;
    for (uint16_t i = 1; i < n; i++) {
        if (pts[i].x != pts[j].x || pts[i].y != pts[j].y) {
            j++;
            pts[j] = pts[i];
        }
    }
    return j + 1;
}

static void convex_hull(const marker_point_t *pts, uint16_t n, marker_point_t *hull_pts, uint16_t *hull_n) {
    if (n < 3) {
        if (n > 0) {
            memcpy(hull_pts, pts, n * sizeof(marker_point_t));
        }
        *hull_n = n;
        return;
    }
    
    for (uint16_t i = 0; i < n && i < MAX_CONTOUR; i++) {
        hull_pts[i] = pts[i];
    }
    uint16_t len = (n < MAX_CONTOUR) ? n : MAX_CONTOUR;
    
    sort_points_insertion(hull_pts, len);
    len = remove_duplicate_points(hull_pts, len);
    
    if (len < 3) {
        *hull_n = len;
        return;
    }
    
    static marker_point_t temp_hull[MAX_CONTOUR];
    uint16_t k = 0;
    
    for (uint16_t i = 0; i < len; i++) {
        while (k >= 2 && cross_product(temp_hull[k-2], temp_hull[k-1], hull_pts[i]) <= 0) {
            k--;
        }
        temp_hull[k++] = hull_pts[i];
    }
    
    uint16_t t = k + 1;
    for (int16_t i = (int16_t)len - 2; i >= 0; i--) {
        while (k >= t && cross_product(temp_hull[k-2], temp_hull[k-1], hull_pts[i]) <= 0) {
            k--;
        }
        temp_hull[k++] = hull_pts[i];
    }
    
    if (k > 1 && temp_hull[0].x == temp_hull[k-1].x && temp_hull[0].y == temp_hull[k-1].y) {
        *hull_n = k - 1;
    } else {
        *hull_n = k;
    }
    
    for (uint16_t i = 0; i < *hull_n && i < MAX_HULL; i++) {
        hull_pts[i] = temp_hull[i];
    }
}

/* ============================ 形状判别 ============================ */

static float compute_hull_area(marker_point_t *hull_pts, uint16_t n) {
    int32_t area2 = 0;
    for (uint16_t i = 0; i < n; i++) {
        uint16_t j = (i + 1) % n;
        area2 += hull_pts[i].x * hull_pts[j].y - hull_pts[j].x * hull_pts[i].y;
    }
    return fabsf((float)area2) * 0.5f;
}

static float compute_perimeter(marker_point_t *pts, uint16_t n) {
    float perimeter = 0.0f;
    for (uint16_t i = 0; i < n; i++) {
        uint16_t j = (i + 1) % n;
        perimeter += distance(pts[i].x, pts[i].y, pts[j].x, pts[j].y);
    }
    return perimeter;
}

static bool is_circle(component_info_t *c) {
    if (c->area < CIRCLE_AREA_MIN || c->area > CIRCLE_AREA_MAX) return false;
    return compute_axis_ratio(c) >= CIRCLE_AXIS_RATIO;
}

static bool is_v_shape(uint16_t label, float *out_roundness) {
    component_info_t *c = &g_components[label];

    if (c->area < V_AREA_MIN || c->area > V_AREA_MAX) return false;
    if (compute_axis_ratio(c) < V_AXIS_RATIO_MIN) return false;

    g_contour_len = trace_contour((uint8_t)label, g_contour);
    if (g_contour_len < 3) return false;

    convex_hull(g_contour, g_contour_len, g_hull, &g_hull_len);
    if (g_hull_len < V_HULL_PTS_MIN || g_hull_len > V_HULL_PTS_MAX) return false;

    float hull_area = compute_hull_area(g_hull, g_hull_len);
    float perimeter = compute_perimeter(g_contour, g_contour_len);
    
    *out_roundness = (perimeter > 0.001f) ? (4.0f * 3.14159f * hull_area) / (perimeter * perimeter) : 0.0f;
    
    return (*out_roundness <= V_MIXED_ROUNDNESS);
}

/* ============================ V形方向计算 ============================ */

static void compute_v_direction(
    marker_point_t *hull_pts, uint16_t hull_n,
    int16_t centroid_x, int16_t centroid_y,
    uint8_t label,
    int16_t bbox_xmin, int16_t bbox_xmax,
    int16_t bbox_ymin, int16_t bbox_ymax,
    int16_t *dir_x, int16_t *dir_y
) {
    if (hull_n < 2) {
        *dir_x = *dir_y = 0;
        return;
    }
    
    float best_mid_x = 0.0f, best_mid_y = 0.0f;
    int16_t max_dist = 0;
    
    for (uint16_t i = 0; i < hull_n; i++) {
        uint16_t j = (i + 1) % hull_n;
        
        float mid_x = (hull_pts[i].x + hull_pts[j].x) * 0.5f;
        float mid_y = (hull_pts[i].y + hull_pts[j].y) * 0.5f;
        
        float edge_dx = (float)(hull_pts[j].x - hull_pts[i].x);
        float edge_dy = (float)(hull_pts[j].y - hull_pts[i].y);
        float edge_len = sqrtf(edge_dx * edge_dx + edge_dy * edge_dy);
        
        if (edge_len < 0.001f) continue;
        
        float perp_dx = -edge_dy / edge_len;
        float perp_dy = edge_dx / edge_len;
        
        for (int16_t d = 1; d <= V_DIR_SEARCH_DEPTH; d++) {
            bool found = false;
            for (int sign = -1; sign <= 1; sign += 2) {
                int16_t px = (int16_t)roundf(mid_x + sign * d * perp_dx);
                int16_t py = (int16_t)roundf(mid_y + sign * d * perp_dy);
                
                if (px >= bbox_xmin && px <= bbox_xmax && py >= bbox_ymin && py <= bbox_ymax) {
                    if (g_label_img[py][px] == label) {
                        if (d > max_dist) {
                            max_dist = d;
                            best_mid_x = mid_x;
                            best_mid_y = mid_y;
                        }
                        found = true;
                        break;
                    }
                }
            }
            if (found) break;
        }
    }
    
    if (max_dist == 0) {
        best_mid_x = 0.0f;
        best_mid_y = 0.0f;
        for (uint16_t i = 0; i < hull_n; i++) {
            best_mid_x += hull_pts[i].x;
            best_mid_y += hull_pts[i].y;
        }
        best_mid_x /= hull_n;
        best_mid_y /= hull_n;
    }
    
    float dx = (float)centroid_x - best_mid_x;
    float dy = (float)centroid_y - best_mid_y;
    float len = sqrtf(dx * dx + dy * dy);
    
    if (len > 0.001f) {
        dx /= len;
        dy /= len;
    }
    
    *dir_x = (int16_t)(dx * 1000.0f);
    *dir_y = (int16_t)(dy * 1000.0f);
}

/* ============================ 组件排序 ============================ */

static uint16_t sort_by_area(uint16_t num_labels, uint16_t *indices) {
    uint16_t count = 0;
    for (uint16_t i = 1; i <= num_labels; i++) {
        if (g_components[i].valid) indices[count++] = i;
    }

    for (uint16_t i = 0; i < count; i++) {
        for (uint16_t j = i + 1; j < count; j++) {
            if (g_components[indices[i]].area < g_components[indices[j]].area) {
                uint16_t tmp = indices[i];
                indices[i] = indices[j];
                indices[j] = tmp;
            }
        }
    }
    return count;
}

/* ============================ 主检测函数 ============================ */

detection_result_t marker_detect(uint8_t binary_img[IMG_H][IMG_W]) {
    detection_result_t result = {0};

    uint16_t num_labels = label_components(binary_img, &result);
    if (num_labels == 0) return result;
    
    uint16_t sorted_indices[MAX_LABELS];
    uint16_t count = sort_by_area(num_labels, sorted_indices);
    
    for (uint16_t i = 0; i < count; i++) {
        uint16_t label = sorted_indices[i];
        component_info_t *c = &g_components[label];

        if (result.v_found) {
            if (is_circle(c) && result.circle_count < MAX_LABELS) {
                result.circles[result.circle_count++] = (marker_point_t){
                    (int16_t)(c->sum_x / c->area),
                    (int16_t)(c->sum_y / c->area)
                };
            }
            continue;
        }

        float roundness;
        if (is_v_shape(label, &roundness)) {
            result.v_found = true;
            result.v_center_x = (int16_t)(c->sum_x / c->area);
            result.v_center_y = (int16_t)(c->sum_y / c->area);

            compute_v_direction(
                g_hull, g_hull_len,
                result.v_center_x, result.v_center_y,
                (uint8_t)label,
                c->bbox_xmin, c->bbox_xmax,
                c->bbox_ymin, c->bbox_ymax,
                &result.v_dir_x, &result.v_dir_y
            );

            result.v_hull_len = g_hull_len;
            memcpy(result.v_hull, g_hull, g_hull_len * sizeof(marker_point_t));

            result.v_contour_len = g_contour_len;
            memcpy(result.v_contour, g_contour, g_contour_len * sizeof(marker_point_t));
        } else if (is_circle(c) && result.circle_count < MAX_LABELS) {
            result.circles[result.circle_count++] = (marker_point_t){
                (int16_t)(c->sum_x / c->area),
                (int16_t)(c->sum_y / c->area)
            };
        }
    }

    return result;
}

/* ============================ 结果打印函数 ============================ */

void marker_detection_print_result(const detection_result_t *result) {
    if (result->v_found) {
        printf("[Marker] V-shape found at (%d, %d), dir=(%d, %d)\n",
               result->v_center_x, result->v_center_y,
               result->v_dir_x, result->v_dir_y);
    } else {
        printf("[Marker] V-shape not found\n");
    }

    if (result->circle_count > 0) {
        printf("[Marker] Found %d circles: ", result->circle_count);
        for (uint16_t i = 0; i < result->circle_count; i++) {
            printf("(%d,%d) ", result->circles[i].x, result->circles[i].y);
        }
        printf("\n");
    }

    if (result->label_overflow) {
        printf("[Marker] Warning: label overflow\n");
    }
}