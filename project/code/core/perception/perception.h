#pragma once

#include "types.h"
#include "hal/imgb/hal_imgb.h"

/* ═══════════════════════════════════════════════════════════════
 *  ground 系结果 (前-left cm, 相对飞机地面投影)
 * ═══════════════════════════════════════════════════════════════ */

typedef struct {
    bool  valid;              /* 本帧是否有有效数据 */
    float confidence;         /* V 识别置信度 0~1 (透传 CYT2) */
    float vc_fwd, vc_left;    /* V 中心 ground 位置 */
    float dir_fwd, dir_left;  /* V 方向 ground 单位向量 (0,0=无方向) */
} cam_v_ground_t;

/* ── API ── */

void perception_init(void);
void perception_sync(void);

/* 运行一次视觉处理: poll 双路, 像素→地面投影, 存结果
 *   q[4] = 姿态四元数 (用于 leveling_matrix), height = 高度 cm */
void perception_update(const float q[4], float height);

/* 读取各路投影结果 */
const cam_v_ground_t *perception_v_ground(uint8 ch);   /* ch=IMGB_CH_A/B */

/* circle 数据 (ground系, 相对飞机投影, 最大 TRACKER_MAX_POINTS) */
uint8 perception_circles_ground(uint8 ch, vec2f_t *out, uint8 max_n);

/* 调试: 读取最后接收的原始像素数据 */
const vision_pixel_t *perception_raw_pixel(uint8 ch);

/* 调试打印: task 层周期调用, 打印最新 V 像素坐标 + pitch */
void perception_print_dbg(void);
uint16 perception_frame_interval(void);
uint16 perception_frame_interval_ch(uint8 ch);  /* ch=0(A) or 1(B), ms */
uint8  perception_dbg_poll(float *ax, float *ay, float *bx, float *by, float *h);
