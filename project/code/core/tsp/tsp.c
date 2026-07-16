#include "tsp.h"
#include "config.h"
#include <string.h>

void tsp_solve(waypoint_t *ordered, const waypoint_t *unordered, uint32 count,
               float start_x, float start_y) {
    if (count == 0) return;
    if (count > CAR_MAX_WAYPOINTS) count = CAR_MAX_WAYPOINTS;

    bool visited[CAR_MAX_WAYPOINTS];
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
