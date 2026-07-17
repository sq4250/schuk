/**
 * waypoint_gen.h — LIT 信标序列 → 滑动窗口 3 航点
 *
 * 自维护窗口: LIT 变更重建序列, 车到达即滑窗.
 * task_car 20Hz 调 window(), 结果直接 CMD 0x30 发车.
 */
#pragma once
#include "core/car_state.h"
#include "zf_common_typedef.h"

/* 获取当前窗口 3 点 (m, NWU) */
void waypoint_gen_window(waypoint_t g[3]);

/* car 位置更新 (cm→m), 用于 TSP 起点 + 到达检测 */
void waypoint_gen_set_car(float world_x_cm, float world_y_cm);
