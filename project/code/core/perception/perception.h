#pragma once

#include "types.h"

/* ═══════════════════════════════════════════════════════════════
 *  ground 系结果 (前-left cm, 相对飞机地面投影)
 * ═══════════════════════════════════════════════════════════════ */

#define IMG_MAX_CIRCLES  8

/* 像素系检测结果 (从 IPC 收到, 本地做 pixel→ray) */
typedef struct {
    bool      v_found;
    float     v_confidence;
    float     v_center_px, v_center_py;
    float     v_dir_px, v_dir_py;
    vec2i16_t circles[IMG_MAX_CIRCLES];
    uint16    circle_count;
    bool      label_overflow;
} vision_pixel_t;

typedef struct {
    bool  valid;
    float confidence;
    float vc_fwd, vc_left;
    float dir_fwd, dir_left;
    float crx, cry;     /* 光线方向(正切), 供光流模块 */
} cam_v_ground_t;

#define IMGB_CH_A  0
#define IMGB_CH_B  1

/* ── API ── */

void perception_init(void);
void perception_sync(void);

/* q[4] = 姿态四元数, height = 高度 cm */
void perception_update(const float q[4], float height);

const cam_v_ground_t *perception_v_ground(uint8 ch);
uint8 perception_circles_ground(uint8 ch, vec2f_t *out, uint8 max_n);
const vision_pixel_t *perception_raw_pixel(uint8 ch);
const float *perception_get_R_c2b(uint8 ch);
const float *perception_get_L(uint8 ch);
const float *perception_get_p_lvl(uint8 ch);

void perception_print_dbg(void);
uint16 perception_frame_interval(void);
uint16 perception_frame_interval_ch(uint8 ch);
uint8  perception_frame_age(uint8 ch);  /* 0 = 本 tick 刚收到新帧 */
uint8 perception_dbg_poll(float *ax, float *ay, float *bx, float *by, float *h);
