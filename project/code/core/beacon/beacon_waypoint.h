#pragma once
#include "zf_common_typedef.h"

typedef struct { float x, y; } waypoint_t;   /* cm NWU */

/* 收集全部 LIT 信标, TSP 排序, 返回 [0..5] 个路点. 车位置从 g_car_n/w_cm 读取. */
uint8 waypoint_gen_all(waypoint_t out[6]);
