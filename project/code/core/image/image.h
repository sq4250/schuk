#pragma once

#include "zf_common_typedef.h"

#define IMG_W           188
#define IMG_H           120

#define BINARY_THRESHOLD    200
#define MAX_LABELS          255
#define MAX_CONTOUR         512
#define MAX_HULL            MAX_CONTOUR

#define MIN_VALID_AREA      1
#define V_AREA_MIN          50
#define V_AREA_MAX          1500
#define V_HULL_PTS_MIN      3
#define V_HULL_PTS_MAX      30
#define V_ROUNDNESS_MAX     0.65f
#define V_AXIS_RATIO_MIN    0.2f
#define V_DIR_SEARCH_DEPTH  50
#define V_EXCLUDE_MARGIN    4

#define CIRCLE_AREA_MIN     0
#define CIRCLE_AREA_MAX     1500
#define CIRCLE_AXIS_RATIO   0.0f

#define TARGET_MASK_X_MIN   84
#define TARGET_MASK_X_MAX   91
#define TARGET_MASK_Y_MIN   55
#define TARGET_MASK_Y_MAX   58

typedef struct {
    int16 pixel_x;
    int16 pixel_y;
} vec2i16_t;

typedef struct {
    bool v_found;
    int16 v_center_pixel_x;
    int16 v_center_pixel_y;
    float v_dir_pixel_x;
    float v_dir_pixel_y;
    vec2i16_t circles[MAX_LABELS];
    uint16 circle_count;
    bool label_overflow;
} detection_result_t;

/* 可视化: 文件作用域 extern, image_detect() 后可用, 不走 IPC */
extern vec2i16_t g_contour[MAX_CONTOUR];
extern uint16 g_contour_len;
extern vec2i16_t g_hull[MAX_HULL];
extern uint16 g_hull_len;

void image_binary(uint8 *image, uint16 width, uint16 height, uint8 threshold);
detection_result_t image_detect(uint8 binary_img[IMG_H][IMG_W]);
