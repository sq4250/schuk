#pragma once

#include "types.h"

/* ═══════════════════════════════════════════════════════════════
 *  信标匹配 + 选点 + 状态机
 *
 *  状态: UNVISITED → LIT → VISITED
 *  导航: LIT中选最近的 → 全VISITED了 → search_pos()猜簇中心
 *
 *  路上看到新亮的 → 立即匹配 → 更新LIT → 切目标
 * ═══════════════════════════════════════════════════════════════ */

typedef enum { BK_UNVISITED=0, BK_LIT, BK_VISITED } bk_state_t;

typedef struct {
    vec2f_t    world;          /* 已知 world 坐标 (cm) */
    vec2f_t    proj_body;      /* body 投影 (cm) */
    bk_state_t state;           /* UNVISITED / LIT / VISITED */
    bool       matched;         /* 本帧匹配成功 */
    uint8      circle_idx;     /* 匹配的 circle 序号 */
    float      match_dist;     /* 匹配距离 (cm) */
    float      world_dist;     /* 飞机→信标 world 距离 (cm) */
    uint16     cooldown;       /* 到达后冷却帧数, >0 时禁止被选 */
} beacon_slot_t;

void  beacon_mgr_init(void);
void  beacon_mgr_update(const vec2f_t *circles, uint8 n, float plane_n, float plane_w, float yaw);

uint8   beacon_mgr_selected(void);          /* 选中信标号, 255=无 */
vec2f_t beacon_mgr_target_body(void);       /* 目标 body 位置 (cm) */
vec2f_t beacon_mgr_search_pos(void);        /* 搜索目标 world 坐标 — 视野外信标最密集区域 */
const beacon_slot_t *beacon_mgr_slots(void);

void beacon_mgr_print_csv(void);
