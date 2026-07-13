#pragma once

#include "zf_common_typedef.h"
#include "types.h"

/* ═══════════════════════════════════════════════════════════════
 *  image_detect — 单路图像 V 形 + 圆形目标检测
 *
 *  移植自 schuck-dual-cam/algo/image.h
 *  输入: 灰度图像 (188×120)
 *  输出: V 中心像素 + 方向像素 + 圆形目标像素
 * ═══════════════════════════════════════════════════════════════ */

#define IMG_W           188
#define IMG_H           120

#define BINARY_THRESHOLD    200
#define MAX_LABELS          255
#define MAX_CONTOUR         1024
#define MAX_HULL            MAX_CONTOUR

#define MIN_VALID_AREA      1
#define V_AREA_MIN          50
#define V_AREA_MAX          1500
#define V_HULL_PTS_MIN      3
#define V_HULL_PTS_MAX      30
#define V_ROUNDNESS_MAX     0.55f
#define V_AXIS_RATIO_MIN    0.45f
#define V_DIR_SEARCH_DEPTH  50
#define V_EXCLUDE_MARGIN    4

#define CIRCLE_AREA_MIN     0
#define CIRCLE_AREA_MAX     1500
#define CIRCLE_AXIS_RATIO   0.0f

#define TARGET_MASK_X_MIN   84
#define TARGET_MASK_X_MAX   91
#define TARGET_MASK_Y_MIN   55
#define TARGET_MASK_Y_MAX   58

/* ── 像素系检测结果 ── */
typedef struct {
    bool   v_found;
    float  v_confidence;
    float  v_center_px, v_center_py;
    float  v_dir_px, v_dir_py;
    vec2i16_t circles[MAX_LABELS];
    uint16 circle_count;
    bool   label_overflow;
} detect_result_t;

/* ── API ── */

/* 二值化: image[width*height], threshold 以上=255, 以下=0 */
void image_binary(uint8 *image, uint16 width, uint16 height, uint8 threshold);

/* 主检测: 输入二值化图像, 输出 V + 圆形目标 */
detect_result_t image_detect(uint8 bin[IMG_H][IMG_W]);

/* 像素 → cam 系视线向量 (鱼眼模型, rx/ry) */
void detect_pixel_to_ray(float px, float py, float *rx, float *ry);

/* 检测中间结果 — 供可视化使用 (image_detect 填充, 有效至下次调用) */
extern vec2i16_t g_contour[MAX_CONTOUR];
extern uint16     g_contour_len;
extern vec2i16_t g_hull[MAX_HULL];
extern uint16     g_hull_len;
