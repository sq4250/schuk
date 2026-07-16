#pragma once

#include "core/car_state.h"
#include "zf_common_typedef.h"

/* 最近邻贪心 TSP — 从小车起始位置出发, 依次访问所有目标点 */
void tsp_solve(waypoint_t *ordered, const waypoint_t *unordered, uint32 count,
               float start_x, float start_y);
