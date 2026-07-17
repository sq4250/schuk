/**
 * tsp.c — 最近邻贪心 TSP 排序
 */
#include "tsp.h"
#include <string.h>

#define TSP_MAX 16

void tsp_solve(tsp_point_t *ordered, const tsp_point_t *unordered, uint32 count,
               float start_x, float start_y) {
    if (count == 0) return;
    if (count > TSP_MAX) count = TSP_MAX;

    bool visited[TSP_MAX];
    memset(visited, 0, sizeof(visited));

    float cur_x = start_x, cur_y = start_y;

    for (uint32 i = 0; i < count; ++i) {
        uint32 best_j = 0;
        float  best_d = 1e9f;
        for (uint32 j = 0; j < count; ++j) {
            if (visited[j]) continue;
            float dx = unordered[j].x - cur_x;
            float dy = unordered[j].y - cur_y;
            float d  = dx * dx + dy * dy;
            if (d < best_d) { best_d = d; best_j = j; }
        }
        ordered[i] = unordered[best_j];
        visited[best_j] = true;
        cur_x = ordered[i].x;
        cur_y = ordered[i].y;
    }
}
