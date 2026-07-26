#pragma once
#include "zf_common_typedef.h"

/* 收集全部 LIT 信标的 slot_id, TSP 排序, 返回 [0..5] 个 */
uint8 waypoint_gen_all(uint8 slot_ids[6]);
