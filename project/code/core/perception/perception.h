#pragma once

#include "types.h"
#include "hal/imgb/hal_imgb.h"
#include "perception_frame.h"

/* ═══════════════════════════════════════════════════════════════
 *  perception — V形 像素→地面 纯几何投影
 *
 *  perception_process_frame()  : V形投影, 像素+姿态+高度→机体地面坐标(cm)
 *  信标处理已移至 beacon_manager (world→pixel 图像空间匹配)
 *
 *  ground 系 = 机体水平投影 (前/左, cm), 不做滤波/跟踪/匹配
 * ═══════════════════════════════════════════════════════════════ */

typedef struct {
    bool  valid;
    float confidence;
    float vc_fwd, vc_left;
    float dir_fwd, dir_left;
    float crx, cry;
} cam_v_ground_t;

/* ── 初始化 ── */
void perception_init(void);
void perception_sync(void);     /* GCS参数更新相机安装角后调用 */

/* ── 主投影: V形像素 → 机体 ground (cm) ── */
perception_frame_t perception_process_frame(const vision_pixel_t *raw,
                                             const float q[4],
                                             float height_cm);

/* ── 图像板轮询 ── */
bool perception_poll_ch(uint8 ch, vision_pixel_t *raw_out);

/* ── 查询最近投影结果 ── */
const cam_v_ground_t *perception_v_ground(uint8 ch);
const vision_pixel_t *perception_raw_pixel(uint8 ch);
const float *perception_get_R_c2b(uint8 ch);
const float *perception_get_L(uint8 ch);
const float *perception_get_p_lvl(uint8 ch);
const float *perception_get_p_cam(uint8 ch);

/* ── 帧时序 ── */
uint16 perception_frame_interval(void);
uint16 perception_frame_interval_ch(uint8 ch);
uint8  perception_frame_age(uint8 ch);
uint8  perception_dbg_poll(float *ax, float *ay, float *bx, float *by, float *h);
