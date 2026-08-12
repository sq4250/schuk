#pragma once

#include "types.h"

/* ═══════════════════════════════════════════════════════════════
 *  beacon_manager — 信标图像空间匹配
 *
 *  职责:
 *    1. 维护信标世界坐标 (场地先验, 编译期固定)
 *    2. 每帧把信标 world→pixel 投影到图像平面
 *    3. 在图像空间与检测圆就近匹配
 *
 *  依赖: projection.h (world_to_pixel), config.h (图像尺寸/内参)
 *
 *  约定:
 *    世界 NWU (cm), 相机外参来自 perception
 *    circles 输入: cam直传绝对像素 (int16, 0~IMG_W-1, 0~IMG_H-1)
 *    匹配距离: 图像像素距离
 * ═══════════════════════════════════════════════════════════════ */

#define BEACON_COUNT         7     /* 场地信标总数 */
#define BEACON_MATCH_PX_GATE 15.0f /* 匹配门限 (像素) */

typedef enum { BK_UNVISITED = 0, BK_LIT = 1 } bk_state_t;

typedef struct {
    vec2f_t    world;           /* 信标世界 NWU (cm), 编译期固定    */
    bk_state_t state;            /* UNVISITED / LIT                 */
    bool       matched;          /* 本帧匹配成功                    */
    bool       was_matched;      /* 上帧 matched                    */
    bool       just_matched;     /* 本帧新匹配 (从 UNVISITED→LIT)   */
    uint8      circle_idx;      /* 匹配的检测圆序号                 */
    float      match_dist_px;   /* 匹配距离 (像素)                  */
    float      matched_nw[2];   /* 匹配圆的 world 坐标 (cm)         */
    uint8      confirm_count;   /* 连续匹配帧数 (≥5 → BK_LIT)       */
    bool       explored;        /* 已知灭灯, 搜索排除               */
    uint8      lost_frames;     /* 连续未匹配帧数                   */
} beacon_slot_t;

/* ── 初始化 ── */
void beacon_mgr_init(void);

/* ── 主匹配 — 图像空间就近匹配 ──
 *   circles    : 检测圆像素 (cam直传, 绝对坐标, int16)
 *   n          : 检测圆数量
 *   car_n/w    : 车世界位置 NWU (cm, 来自车端INS)
 *   v_fwd/left : V-shape 在飞机机体系 ground 位置 (cm, 来自视觉)
 *   h_cm       : 飞机距地面高度 (cm)
 *   yaw_rad    : 飞机世界航向 (rad)
 *   q[4]       : 飞机姿态四元数 body→world (仅roll/pitch)
 *   R_c2b      : cam→body 旋转 (3×3 列主序)
 *   p_cam      : cam 在 body 系位置 (cm, 3分量) */
void beacon_mgr_update(const vec2i16_t *circles, uint8 n,
                       float car_n, float car_w,
                       float v_fwd, float v_left, float h_cm,
                       float yaw_rad, const float q[4],
                       const float R_c2b[9], const float p_cam[3]);

const beacon_slot_t *beacon_mgr_slots(void);

/* ── 调试 ── */
void beacon_mgr_print_proj(float car_n, float car_w,
                           float v_fwd, float v_left, float h_cm,
                           float yaw_rad, const float q[4],
                           const float R_c2b[9], const float p_cam[3]);

uint8        beacon_mgr_proj_count(void);
const float *beacon_mgr_proj_px(uint8 i);    /* 返回 [px, py] 相对光心, 失败返回 [-999, -999] */
