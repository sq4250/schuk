#pragma once

#include "core/car_state.h"
#include "config.h"
#include "zf_common_typedef.h"

typedef struct {
    waypoint_t wps[CAR_MAX_WAYPOINTS];
    uint32     count;
    uint32     idx;
    bool       reached[CAR_MAX_WAYPOINTS];
} waypoint_mgr_t;

void waypoint_mgr_init(waypoint_mgr_t *mgr, const waypoint_t *wps, uint32 count);

/* 获取当前航点三窗口: [当前, 下一个, 下下个] */
bool waypoint_mgr_get_window(waypoint_mgr_t *mgr,
                             waypoint_t *g1, waypoint_t *g2, waypoint_t *g3);

/* 标记当前航点已到达, 推进内部 idx */
void waypoint_mgr_mark_reached(waypoint_mgr_t *mgr);

/* vst 线段 prev→next 是否穿过当前目标点 (到达检测) */
bool waypoint_mgr_check_hit(const waypoint_mgr_t *mgr,
                            const vst_state_t *prev, const vst_state_t *next);

uint32 waypoint_mgr_reached_count(const waypoint_mgr_t *mgr);
