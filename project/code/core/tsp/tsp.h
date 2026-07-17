/**
 * tsp.h — 最近邻贪心 TSP 排序 (O(n²), n≤16)
 */
#ifndef TSP_H
#define TSP_H
#include "zf_common_typedef.h"

typedef struct { float x, y; } tsp_point_t;

void tsp_solve(tsp_point_t *ordered, const tsp_point_t *unordered, uint32 count,
               float start_x, float start_y);

#endif
