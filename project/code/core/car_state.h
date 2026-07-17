#pragma once

#include "zf_common_typedef.h"

/* ═══════════════════════════════════════════════════
 *  阿克曼小车共享类型 (飞控 ↔ 小车 一致)
 * ═══════════════════════════════════════════════════ */

typedef struct {
    float x, y, theta, v, delta;
} vst_state_t;

typedef struct {
    float x, y;
} waypoint_t;

typedef struct {
    float a;       /* 纵向加速度 [m/s²] */
    float omega;   /* 前轮转角角速度 [rad/s] */
} planner_action_t;
