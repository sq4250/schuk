#pragma once

#include "types.h"
#include <stdbool.h>

/* ── 可调参数 ── */
#define BEACON_COUNT  6  /* 场地信标总数 */

/* ═══════════════════════════════════════════════════════════════
 *  信标匹配
 *
 *  状态: UNVISITED → LIT (匹配即亮, 只加不删)
 *  全局贪心匹配 (B×C距离矩阵, 最小优先)
 *  可见性: FOV多边形 ∩ 距离<200cm
 * ═══════════════════════════════════════════════════════════════ */

typedef enum { BK_UNVISITED=0, BK_LIT } bk_state_t;

typedef struct {
    vec2f_t    world;          /* 已知 world 坐标 (cm) */
    bk_state_t state;           /* UNVISITED / LIT */
    bool       matched;         /* 本帧匹配成功 */
    bool       was_matched;     /* 上一帧 matched, 用于检测重匹配 */
    bool       just_matched;    /* 本帧新匹配 (bear清hidden) */
    bool       visible;         /* 本帧在可见范围内 (FOV∩200cm) */
    uint8      circle_idx;     /* 匹配的 circle 序号 */
    float      match_dist;     /* 匹配距离 (cm) */
    float      matched_nw[2];  /* 匹配圆的 world 坐标: 视觉推算信标位置 (cm) */
    float      world_dist;     /* 车→信标 world 距离 (cm) */
    bool       explored;       /* 已知灭灯, 搜索排除 */
    uint8      lost_frames;    /* 连续未匹配帧数 */
} beacon_slot_t;

void  beacon_mgr_init(void);
void  beacon_mgr_update(const vec2f_t *circles, uint8 n,
                         float v_fwd, float v_left,
                         float car_n, float car_w, float yaw,
                         const float R_c2b[9], const float L[9],
                         const float p_lvl[3], float h_cm);

const beacon_slot_t *beacon_mgr_slots(void);

/* 本帧 circle→world 后的圈世界坐标 (cm), 零匹配开销 */
uint8        beacon_mgr_circle_count(void);
const float *beacon_mgr_circle_world(uint8 i);  /* 返回 [n, w] */
