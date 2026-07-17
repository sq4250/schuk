#pragma once

#include "types.h"
#include <stdbool.h>

/* ═══════════════════════════════════════════════════════════════
 *  信标匹配 + 选点 + 状态机
 *
 *  状态: UNVISITED → LIT → VISITED
 *  导航: LIT中选最近的 → 全VISITED了 → search_pos()猜簇中心
 *
 *  路上看到新亮的 → 立即匹配 → 更新LIT → 切目标
 * ═══════════════════════════════════════════════════════════════ */

typedef enum { BK_UNVISITED=0, BK_LIT } bk_state_t;

typedef struct {
    vec2f_t    world;          /* 已知 world 坐标 (cm) */
    bk_state_t state;           /* UNVISITED / LIT / VISITED */
    bool       matched;         /* 本帧匹配成功 */
    bool       visible;         /* 本帧在可见范围内 (FOV∩200cm) */
    uint8      circle_idx;     /* 匹配的 circle 序号 */
    float      match_dist;     /* 匹配距离 (cm) */
    float      world_dist;     /* 车→信标 world 距离 (cm) */
    bool       explored;       /* 已知灭灯, 搜索排除. 踩灭→全局复位 */
    uint8      lost_frames;    /* 连续未匹配帧数, >=LOST_FRAMES→灭灯 */
} beacon_slot_t;

void  beacon_mgr_init(void);
void  beacon_mgr_update(const vec2f_t *circles, uint8 n,
                         float v_fwd, float v_left,
                         float car_n, float car_w, float yaw,
                         const float R_c2b[9], const float L[9],
                         const float p_lvl[3], float h_cm);

const beacon_slot_t *beacon_mgr_slots(void);

void beacon_mgr_print_csv(void);
