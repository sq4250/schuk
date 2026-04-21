/**
 * @file marker_detection.h
 * @brief V形与圆形标志检测接口
 *
 * 特性：
 * - 无动态内存分配
 * - 静态内存池预分配
 * - 适配带FPU的MCU（TC264、CYT4BB7等）
 */

#ifndef MARKER_DETECTION_H
#define MARKER_DETECTION_H

#include <stdbool.h>
#include <stddef.h>
#include "zf_common_typedef.h"
#include "shared_memory.h"
#include "common.h"

/* ============================ 图像参数 ============================ */

#define IMG_W           188
#define IMG_H           120

/* ============================ 检测参数 ============================ */

#define BINARY_THRESHOLD    220
#define MAX_LABELS          255
#define MAX_CONTOUR         512
#define MAX_HULL            MAX_CONTOUR

#define MIN_VALID_AREA      1
#define V_AREA_MIN          50
#define V_AREA_MAX          1500
#define V_HULL_PTS_MIN      3
#define V_HULL_PTS_MAX      30
#define V_ROUNDNESS_MAX     0.80f
#define V_AXIS_RATIO_MIN    0.10f
#define CIRCLE_AREA_MIN     0
#define CIRCLE_AREA_MAX     1500
#define CIRCLE_AXIS_RATIO   0.0f
#define V_DIR_SEARCH_DEPTH  50
#define V_BEACON_EXCLUDE_PAD     4

// 目标点屏蔽范围
#define TARGET_MASK_X_MIN   105
#define TARGET_MASK_X_MAX   111
#define TARGET_MASK_Y_MIN   58
#define TARGET_MASK_Y_MAX   63

/* ============================ 数据结构 ============================ */

typedef struct {
    bool v_found;
    int16_t v_center_x;
    int16_t v_center_y;
    float v_dir_x;
    float v_dir_y;
    tuple_i16_t v_hull[MAX_HULL];
    uint16_t v_hull_len;
    tuple_i16_t v_contour[MAX_CONTOUR];
    uint16_t v_contour_len;
    tuple_i16_t circles[MAX_LABELS];
    uint16_t circle_count;
    bool label_overflow;
} detection_result_t;

typedef struct {
    bool valid;
    int16_t x;
    int16_t y;
} target_point_t;

/* ============================ 内部数据结构 ============================ */

typedef struct {
    uint32_t sum_x;
    uint32_t sum_y;
    uint32_t sum_xx;
    uint32_t sum_xy;
    uint32_t sum_yy;
    int16_t bbox_xmin;
    int16_t bbox_ymin;
    int16_t bbox_xmax;
    int16_t bbox_ymax;
    uint16_t area;
    bool valid;
} component_info_t;

typedef struct {
    uint8 parent[MAX_LABELS + 1];
    uint8 rank[MAX_LABELS + 1];
} union_find_t;

typedef struct {
    int16_t xmin;
    int16_t ymin;
    int16_t xmax;
    int16_t ymax;
    bool valid;
} exclusion_region_t;

/* ============================ 函数声明 ============================ */

void image_binary(uint8_t *image, uint16_t width, uint16_t height, uint8_t threshold);
detection_result_t marker_detect(uint8_t binary_img[IMG_H][IMG_W]);
void marker_draw_v_shape(const detection_result_t *result);
SHARED_MEMORY_DECLARE(detection_result_t, detection_result);
SHARED_MEMORY_DECLARE(target_point_t, target_point);

#endif /* MARKER_DETECTION_H */
