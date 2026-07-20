/**
 * beacon_waypoint.h — LIT 信标 → TSP 排序 → 3 点窗口
 *
 * 纯视觉上报: 过点判断已移至车端.
 * 飞机只负责看 LIT, TSP 排序, 取前 3 发给车.
 */
#pragma once
#include "core/car_state.h"
#include "zf_common_typedef.h"

/* 获取当前窗口 3 点 (m, NWU) — TSP 排序后前 3 */
void waypoint_gen_window(waypoint_t g[3]);

/* 当前 LIT 信标数量 */
uint8 waypoint_gen_lit_count(void);

/* car 位置更新 (cm→m), 用于 TSP 起点 */
void waypoint_gen_set_car(float world_x_cm, float world_y_cm);

/* 无条件调试打印: 信标匹配 + 可见状态 */
void waypoint_gen_debug(void);

/* 最近 LIT 信标坐标 (m), 无LIT返回 false */
bool waypoint_gen_nearest_lit(float *n, float *w);
