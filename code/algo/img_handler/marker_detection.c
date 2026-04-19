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
#include "zf_common_font.h"
#include "zf_device_tft180.h"
#include <string.h>
#include <math.h>

SHARED_MEMORY_DEFINE(detection_result_t, detection_result);
SHARED_MEMORY_DEFINE(target_point_t, target_point);

/* ============================ 全局缓冲区 ============================ */

static uint8 label_img[IMG_H][IMG_W];
static component_info_t components[MAX_LABELS + 1];
static tuple_i16_t contour[MAX_CONTOUR];
static tuple_i16_t hull[MAX_HULL];
static uint16 contour_len;
static uint16 hull_len;

void image_binary(uint8 *image, uint16 width, uint16 height, uint8 threshold) {
    uint32 total = (uint32)width * height;
    for (uint32 i = 0; i < total; ++i) {
        image[i] = (image[i] >= threshold) ? 255 : 0;
    }
}

/* ============================ 辅助函数 ============================ */

static inline float distance(int16 x1, int16 y1, int16 x2, int16 y2) {
    float dx = (float)(x1 - x2);
    float dy = (float)(y1 - y2);
    return sqrtf(dx * dx + dy * dy);
}

static inline int32_t cross_product(tuple_i16_t o, tuple_i16_t a, tuple_i16_t b) {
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

static inline bool is_masked_target_point(int16 x, int16 y) {
    return (x >= TARGET_MASK_X_MIN && x <= TARGET_MASK_X_MAX &&
            y >= TARGET_MASK_Y_MIN && y <= TARGET_MASK_Y_MAX);
}

static inline bool is_in_exclusion_region(const exclusion_region_t *region, int16 x, int16 y) {
    return (region->valid &&
            x >= region->xmin && x <= region->xmax &&
            y >= region->ymin && y <= region->ymax);
}

static void build_v_exclusion_region(const component_info_t *c, exclusion_region_t *region) {
    region->xmin = (c->bbox_xmin > V_BEACON_EXCLUDE_PAD) ? (int16)(c->bbox_xmin - V_BEACON_EXCLUDE_PAD) : 0;
    region->ymin = (c->bbox_ymin > V_BEACON_EXCLUDE_PAD) ? (int16)(c->bbox_ymin - V_BEACON_EXCLUDE_PAD) : 0;
    region->xmax = (c->bbox_xmax + V_BEACON_EXCLUDE_PAD < IMG_W) ? (int16)(c->bbox_xmax + V_BEACON_EXCLUDE_PAD) : (IMG_W - 1);
    region->ymax = (c->bbox_ymax + V_BEACON_EXCLUDE_PAD < IMG_H) ? (int16)(c->bbox_ymax + V_BEACON_EXCLUDE_PAD) : (IMG_H - 1);
    region->valid = true;
}

static void filter_circles_in_region(detection_result_t *result, const exclusion_region_t *region) {
    uint16 write_idx = 0;

    for (uint16 read_idx = 0; read_idx < result->circle_count; ++read_idx) {
        tuple_i16_t circle = result->circles[read_idx];
        if (is_in_exclusion_region(region, circle.x, circle.y)) {
            continue;
        }
        result->circles[write_idx++] = circle;
    }

    result->circle_count = write_idx;
}

static void append_circle_if_valid(detection_result_t *result, const component_info_t *c, const exclusion_region_t *region) {
    int16 center_x = (int16)(c->sum_x / c->area);
    int16 center_y = (int16)(c->sum_y / c->area);

    if (is_masked_target_point(center_x, center_y)) {
        return;
    }

    if (is_in_exclusion_region(region, center_x, center_y)) {
        return;
    }

    if (result->circle_count < MAX_LABELS) {
        result->circles[result->circle_count++] = (tuple_i16_t){center_x, center_y};
    }
}


/* ============================ 并查集（按秩合并优化） ============================ */

static void uf_init(union_find_t *uf) {
    for (uint16 i = 0; i <= MAX_LABELS; i++) {
        uf->parent[i] = (uint8)i;
        uf->rank[i] = 0;
    }
}

static uint8 uf_find(union_find_t *uf, uint8 x) {
    uint8 root = x;
    while (uf->parent[root] != root) {
        root = uf->parent[root];
    }
    while (uf->parent[x] != root) {
        uint8 next = uf->parent[x];
        uf->parent[x] = root;
        x = next;
    }
    return root;
}

static void uf_union(union_find_t *uf, uint8 a, uint8 b) {
    uint8 ra = uf_find(uf, a);
    uint8 rb = uf_find(uf, b);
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

static void uf_flatten(union_find_t *uf) {
    for (uint16 i = 1; i <= MAX_LABELS; i++) {
        uf->parent[i] = uf_find(uf, (uint8)i);
    }
}

/* ============================ 连通组件标记（优化版） ============================ */

static uint16 label_components(detection_result_t *res, uint8 binary_img[IMG_H][IMG_W]) {
    union_find_t uf;
    uf_init(&uf);
    
    uint16 next_label = 1;
    bool overflow = false;
    
    memset(label_img, 0, sizeof(label_img));
    
    for (int16 y = 0; y < IMG_H; y++) {
        for (int16 x = 0; x < IMG_W; x++) {
            if (binary_img[y][x] == 0) continue;
            
            uint8 neighbors[4], cnt = 0;
            if (x > 0 && y > 0 && label_img[y-1][x-1]) neighbors[cnt++] = label_img[y-1][x-1];
            if (y > 0 && label_img[y-1][x]) neighbors[cnt++] = label_img[y-1][x];
            if (x < IMG_W-1 && y > 0 && label_img[y-1][x+1]) neighbors[cnt++] = label_img[y-1][x+1];
            if (x > 0 && label_img[y][x-1]) neighbors[cnt++] = label_img[y][x-1];
            
            if (cnt == 0) {
                if (next_label < MAX_LABELS) {
                    label_img[y][x] = next_label++;
                } else {
                    overflow = true;
                }
            } else {
                uint8 min_label = neighbors[0];
                for (uint8 i = 1; i < cnt; i++) {
                    if (neighbors[i] < min_label) min_label = neighbors[i];
                }
                label_img[y][x] = min_label;
                for (uint8 i = 0; i < cnt; i++) {
                    if (neighbors[i] != min_label) uf_union(&uf, min_label, neighbors[i]);
                }
            }
        }
    }
    
    uf_flatten(&uf);
    
    static uint8 remap[MAX_LABELS + 1];
    uint8 new_label = 0;
    memset(remap, 0, sizeof(remap));
    
    memset(&components[1], 0, MAX_LABELS * sizeof(component_info_t));
    for (uint16 i = 1; i <= MAX_LABELS; i++) {
        components[i].bbox_xmin = IMG_W;
        components[i].bbox_ymin = IMG_H;
        components[i].bbox_xmax = -1;
        components[i].bbox_ymax = -1;
    }
    
    for (int16 y = 0; y < IMG_H; y++) {
        for (int16 x = 0; x < IMG_W; x++) {
            uint8 lbl = label_img[y][x];
            if (lbl == 0) continue;
            
            uint8 root = uf.parent[lbl];
            if (remap[root] == 0) {
                if (new_label < MAX_LABELS) remap[root] = ++new_label;
                else continue;
            }
            uint8 new_lbl = remap[root];
            label_img[y][x] = new_lbl;
            
            component_info_t *c = &components[new_lbl];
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
    
    for (uint16 i = 1; i <= new_label; i++) {
        components[i].valid = (components[i].area >= MIN_VALID_AREA);
    }
    
    res->label_overflow = overflow;
    return new_label;
}

/* ============================ 轮廓追踪 ============================ */

static const int8_t dx8[8] = {1, 1, 0, -1, -1, -1, 0, 1};
static const int8_t dy8[8] = {0, 1, 1, 1, 0, -1, -1, -1};

static inline int8_t get_back_dir(int16 cur_x, int16 cur_y, int16 prev_x, int16 prev_y) {
    int16 dx = prev_x - cur_x;
    int16 dy = prev_y - cur_y;
    if (dx == 1 && dy == 0) return 0;
    if (dx == 1 && dy == 1) return 1;
    if (dx == 0 && dy == 1) return 2;
    if (dx == -1 && dy == 1) return 3;
    if (dx == -1 && dy == 0) return 4;
    if (dx == -1 && dy == -1) return 5;
    if (dx == 0 && dy == -1) return 6;
    return 7;
}

static uint16 trace_contour(uint8 label, tuple_i16_t *out_pts) {
    component_info_t *c = &components[label];
    int16 start_x = -1, start_y = -1;
    bool check_left_edge = true;
    
    for (int16 y = c->bbox_ymin; y <= c->bbox_ymax && start_x < 0; y++) {
        for (int16 x = c->bbox_xmin; x <= c->bbox_xmax; x++) {
            if (label_img[y][x] == label) {
                if (!check_left_edge || x == 0 || label_img[y][x-1] != label) {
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
    
    int16 cur_x = start_x, cur_y = start_y;
    int16 prev_x = (start_x > 0) ? start_x - 1 : 0;
    int16 prev_y = start_y;
    uint16 count = 0;
    
    do {
        if (count >= MAX_CONTOUR) break;
        out_pts[count].x = cur_x;
        out_pts[count].y = cur_y;
        count++;
        
        int8_t back_dir = get_back_dir(cur_x, cur_y, prev_x, prev_y);
        
        bool found = false;
        for (int8_t i = 0; i < 8; i++) {
            int8_t dir = (back_dir + 1 + i) & 7;
            int16 nx = cur_x + dx8[dir];
            int16 ny = cur_y + dy8[dir];
            
            if (nx >= 0 && nx < IMG_W && ny >= 0 && ny < IMG_H && label_img[ny][nx] == label) {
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

static void sort_points_insertion(tuple_i16_t *pts, uint16 n) {
    for (uint16 i = 1; i < n; i++) {
        tuple_i16_t key = pts[i];
        int16 j = (int16)i - 1;
        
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

static uint16 remove_duplicate_points(tuple_i16_t *pts, uint16 n) {
    if (n <= 1) return n;
    
    uint16 j = 0;
    for (uint16 i = 1; i < n; i++) {
        if (pts[i].x != pts[j].x || pts[i].y != pts[j].y) {
            j++;
            pts[j] = pts[i];
        }
    }
    return j + 1;
}

static void convex_hull(const tuple_i16_t *pts, uint16 n, tuple_i16_t *hull_pts, uint16 *hull_n) {
    if (n < 3) {
        if (n > 0) {
            memcpy(hull_pts, pts, n * sizeof(tuple_i16_t));
        }
        *hull_n = n;
        return;
    }
    
    for (uint16 i = 0; i < n && i < MAX_CONTOUR; i++) {
        hull_pts[i] = pts[i];
    }
    uint16 len = (n < MAX_CONTOUR) ? n : MAX_CONTOUR;
    
    sort_points_insertion(hull_pts, len);
    len = remove_duplicate_points(hull_pts, len);
    
    if (len < 3) {
        *hull_n = len;
        return;
    }
    
    static tuple_i16_t temp_hull[MAX_CONTOUR];
    uint16 k = 0;
    
    for (uint16 i = 0; i < len; i++) {
        while (k >= 2 && cross_product(temp_hull[k-2], temp_hull[k-1], hull_pts[i]) <= 0) {
            k--;
        }
        temp_hull[k++] = hull_pts[i];
    }
    
    uint16 t = k + 1;
    for (int16 i = (int16)len - 2; i >= 0; i--) {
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
    
    for (uint16 i = 0; i < *hull_n && i < MAX_HULL; i++) {
        hull_pts[i] = temp_hull[i];
    }
}

/* ============================ 形状判别 ============================ */

static float compute_perimeter(tuple_i16_t *pts, uint16 n) {
    float perimeter = 0.0f;
    for (uint16 i = 0; i < n; i++) {
        uint16 j = (i + 1) % n;
        perimeter += distance(pts[i].x, pts[i].y, pts[j].x, pts[j].y);
    }
    return perimeter;
}

static bool is_circle(component_info_t *c) {
    if (c->area < CIRCLE_AREA_MIN || c->area > CIRCLE_AREA_MAX) return false;
    return compute_axis_ratio(c) >= CIRCLE_AXIS_RATIO;
}

static float compute_contour_area(tuple_i16_t *pts, uint16 n) {
    if (n < 3) return 0.0f;
    int32_t area2 = 0;
    for (uint16 i = 0; i < n; i++) {
        uint16 j = (i + 1) % n;
        area2 += pts[i].x * pts[j].y - pts[j].x * pts[i].y;
    }
    return fabsf((float)area2) * 0.5f;
}

static bool is_v_shape(uint16 label, float *out_roundness) {
    component_info_t *c = &components[label];
    
    if (c->area < V_AREA_MIN || c->area > V_AREA_MAX) return false;
    if (compute_axis_ratio(c) < V_AXIS_RATIO_MIN) return false;
    
    contour_len = trace_contour((uint8)label, contour);
    if (contour_len < 3) return false;
    
    convex_hull(contour, contour_len, hull, &hull_len);
    if (hull_len < V_HULL_PTS_MIN || hull_len > V_HULL_PTS_MAX) return false;
    
    float contour_area = compute_contour_area(contour, contour_len);
    float perimeter = compute_perimeter(contour, contour_len);
    
    *out_roundness = (perimeter > 0.001f) ? (4.0f * 3.14159f * contour_area) / (perimeter * perimeter) : 0.0f;
    
    return (*out_roundness <= V_ROUNDNESS_MAX);
}

/* ============================ V形方向计算 ============================ */

static void compute_v_direction(
    tuple_i16_t *hull_pts, uint16 hull_n,
    int16 centroid_x, int16 centroid_y,
    uint8 label,
    int16 bbox_xmin, int16 bbox_xmax,
    int16 bbox_ymin, int16 bbox_ymax,
    float *dir_x, float *dir_y
) {
    if (hull_n < 2) {
        *dir_x = 0.0f;
        *dir_y = 0.0f;
        return;
    }
    
    float best_mid_x = 0.0f, best_mid_y = 0.0f;
    int16 max_dist = 0;
    
    for (uint16 i = 0; i < hull_n; i++) {
        uint16 j = (i + 1) % hull_n;
        
        float mid_x = (hull_pts[i].x + hull_pts[j].x) * 0.5f;
        float mid_y = (hull_pts[i].y + hull_pts[j].y) * 0.5f;
        
        float edge_dx = (float)(hull_pts[j].x - hull_pts[i].x);
        float edge_dy = (float)(hull_pts[j].y - hull_pts[i].y);
        float edge_len = sqrtf(edge_dx * edge_dx + edge_dy * edge_dy);
        
        if (edge_len < 0.001f) continue;
        
        float perp_dx = -edge_dy / edge_len;
        float perp_dy = edge_dx / edge_len;
        
        for (int16 d = 1; d <= V_DIR_SEARCH_DEPTH; d++) {
            bool found = false;
            for (int sign = -1; sign <= 1; sign += 2) {
                int16 px = (int16)roundf(mid_x + sign * d * perp_dx);
                int16 py = (int16)roundf(mid_y + sign * d * perp_dy);
                
                if (px >= bbox_xmin && px <= bbox_xmax && py >= bbox_ymin && py <= bbox_ymax) {
                    if (label_img[py][px] == label) {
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
        for (uint16 i = 0; i < hull_n; i++) {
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
    
    *dir_x = dx;
    *dir_y = dy;
}

/* ============================ 组件排序 ============================ */

static uint16 sort_by_area(uint16 num_labels, uint16 *indices) {
    uint16 count = 0;
    for (uint16 i = 1; i <= num_labels; i++) {
        if (components[i].valid) indices[count++] = i;
    }
    
    for (uint16 i = 1; i < count; i++) {
        uint16 key = indices[i];
        int16 j = (int16)i - 1;
        
        while (j >= 0 && components[indices[j]].area < components[key].area) {
            indices[j + 1] = indices[j];
            j--;
        }
        indices[j + 1] = key;
    }
    return count;
}

/* ============================ 主检测函数 ============================ */

detection_result_t marker_detect(uint8 binary_img[IMG_H][IMG_W]) {
    detection_result_t result = {0};
    exclusion_region_t v_exclusion = {0};
    
    uint16 num_labels = label_components(&result, binary_img);
    if (num_labels == 0) return result;
    
    uint16 sorted_indices[MAX_LABELS];
    uint16 count = sort_by_area(num_labels, sorted_indices);
    
    for (uint16 i = 0; i < count; i++) {
        uint16 label = sorted_indices[i];
        component_info_t *c = &components[label];
        
        if (result.v_found) {
            if (is_circle(c)) {
                append_circle_if_valid(&result, c, &v_exclusion);
            }
            continue;
        }
        
        float roundness;
        if (is_v_shape(label, &roundness)) {
            result.v_found = true;
            result.v_center_x = (int16)(c->sum_x / c->area);
            result.v_center_y = (int16)(c->sum_y / c->area);
            // Expand the V bounding box to suppress nearby light blobs misclassified as beacons.
            build_v_exclusion_region(c, &v_exclusion);
            filter_circles_in_region(&result, &v_exclusion);
            
            compute_v_direction(
                hull, hull_len,
                result.v_center_x, result.v_center_y,
                (uint8)label,
                c->bbox_xmin, c->bbox_xmax,
                c->bbox_ymin, c->bbox_ymax,
                &result.v_dir_x, &result.v_dir_y
            );
            
            result.v_hull_len = hull_len;
            memcpy(result.v_hull, hull, hull_len * sizeof(tuple_i16_t));
            
            result.v_contour_len = contour_len;
            memcpy(result.v_contour, contour, contour_len * sizeof(tuple_i16_t));
        } else if (is_circle(c)) {
            append_circle_if_valid(&result, c, &v_exclusion);
        }
    }
    
    return result;
}

void marker_draw_v_shape(const detection_result_t *result)
{
    // if (!result->v_found)
    //     return;

    int16 display_x = (result->v_center_x * 160) / IMG_W;
    int16 display_y = (result->v_center_y * 128) / IMG_H;

    if (display_x >= 0 && display_x < 160 && display_y >= 0 && display_y < 128)
    {
        tft180_draw_point(display_x, display_y, RGB565_GREEN);

        int16 end_x = (int16)(display_x + result->v_dir_x * 20.0f);
        int16 end_y = (int16)(display_y + result->v_dir_y * 20.0f);

        if (end_x < 0) end_x = 0;
        if (end_x >= 160) end_x = 159;
        if (end_y < 0) end_y = 0;
        if (end_y >= 128) end_y = 127;

        tft180_draw_line(display_x, display_y, end_x, end_y, RGB565_GREEN);
    }

    // // 绘制V形凸包
    if (result->v_hull_len >= 3)
    {
        for (uint16 i = 0; i < result->v_hull_len; i++)
        {
            uint16 next_i = (i + 1) % result->v_hull_len;
            int16 x1 = (result->v_hull[i].x * 160) / IMG_W;
            int16 y1 = (result->v_hull[i].y * 128) / IMG_H;
            int16 x2 = (result->v_hull[next_i].x * 160) / IMG_W;
            int16 y2 = (result->v_hull[next_i].y * 128) / IMG_H;

            if (x1 >= 0 && x1 < 160 && y1 >= 0 && y1 < 128 &&
                x2 >= 0 && x2 < 160 && y2 >= 0 && y2 < 128)
            {
                tft180_draw_line(x1, y1, x2, y2, RGB565_BLUE);
            }
        }
    }

    // 绘制V形轮廓
    if (result->v_contour_len >= 2)
    {
        for (uint16 i = 0; i < result->v_contour_len; i++)
        {
            uint16 next_i = (i + 1) % result->v_contour_len;
            int16 x1 = (result->v_contour[i].x * 160) / IMG_W;
            int16 y1 = (result->v_contour[i].y * 128) / IMG_H;
            int16 x2 = (result->v_contour[next_i].x * 160) / IMG_W;
            int16 y2 = (result->v_contour[next_i].y * 128) / IMG_H;

            if (x1 >= 0 && x1 < 160 && y1 >= 0 && y1 < 128 &&
                x2 >= 0 && x2 < 160 && y2 >= 0 && y2 < 128)
            {
                tft180_draw_line(x1, y1, x2, y2, RGB565_RED);
            }
        }
    }

    // if (result->circle_count <= 0) return;
    for (uint16 i = 0; i < result->circle_count; ++i) {
        int16 x = (result->circles[i].x * 160) / IMG_W;
        int16 y = (result->circles[i].y * 128) / IMG_H;
        tft180_draw_line(x, 1,   x, 127, RGB565_CYAN);
        tft180_draw_line(1, y, 159,   y, RGB565_CYAN);
    }
}
