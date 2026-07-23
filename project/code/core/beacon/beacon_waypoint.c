#include "beacon_waypoint.h"
#include "beacon_state.h"
#include "core/tsp/tsp.h"
#include <string.h>

extern volatile float g_car_n_cm, g_car_w_cm;

uint8 waypoint_gen_all(waypoint_t out[6]) {
    /* 收集全部 LIT */
    uint8 n = 0;
    for (uint8 i = 0; i < g_bk.beacon_count && n < 6; i++) {
        if (g_bk.beacons[i].state == BK_ST_LIT) {
            out[n].x = g_bk.beacons[i].world_n;
            out[n].y = g_bk.beacons[i].world_w;
            n++;
        }
    }
    if (n <= 1) return n;

    /* TSP 排序: 以车当前位置为起点 */
    tsp_solve((tsp_point_t *)out, (const tsp_point_t *)out, n, g_car_n_cm, g_car_w_cm);
    return n;
}
