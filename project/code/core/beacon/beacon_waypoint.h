#pragma once
#include "zf_common_typedef.h"
#include "beacon_manager.h"

/* 收集全部 LIT 信标的 slot_id, TSP 排序, 返回 [0..BEACON_COUNT-1] 个 */
uint8 waypoint_gen_all(uint8 slot_ids[BEACON_COUNT]);
