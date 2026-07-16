#include "waypoint_mgr.h"
#include "core/car_utils/car_utils.h"
#include "config.h"
#include <string.h>

void waypoint_mgr_init(waypoint_mgr_t *mgr, const waypoint_t *wps, uint32 count) {
    if (count > CAR_MAX_WAYPOINTS) count = CAR_MAX_WAYPOINTS;
    memcpy(mgr->wps, wps, count * sizeof(waypoint_t));
    mgr->count = count;
    mgr->idx   = 0;
    for (uint32 i = 0; i < CAR_MAX_WAYPOINTS; ++i) mgr->reached[i] = false;
}

bool waypoint_mgr_get_window(waypoint_mgr_t *mgr,
                             waypoint_t *g1, waypoint_t *g2, waypoint_t *g3) {
    while (mgr->idx < mgr->count && mgr->reached[mgr->idx]) mgr->idx++;
    if (mgr->idx >= mgr->count) return false;

    uint32 ci  = mgr->idx;
    uint32 ni  = (ci + 1 < mgr->count) ? ci + 1 : mgr->count - 1;
    uint32 n2i = (ci + 2 < mgr->count) ? ci + 2 : mgr->count - 1;
    *g1 = mgr->wps[ci];
    *g2 = mgr->wps[ni];
    *g3 = mgr->wps[n2i];
    return true;
}

void waypoint_mgr_mark_reached(waypoint_mgr_t *mgr) {
    if (mgr->idx < mgr->count && !mgr->reached[mgr->idx]) {
        mgr->reached[mgr->idx] = true;
    }
}

bool waypoint_mgr_check_hit(const waypoint_mgr_t *mgr,
                            const vst_state_t *prev, const vst_state_t *next) {
    if (mgr->idx >= mgr->count || mgr->reached[mgr->idx]) return false;
    const waypoint_t *t = &mgr->wps[mgr->idx];
    return car_check_hit(prev->x, prev->y, next->x, next->y,
                         t->x, t->y, CAR_TOL_XY);
}

uint32 waypoint_mgr_reached_count(const waypoint_mgr_t *mgr) {
    uint32 n = 0;
    for (uint32 i = 0; i < mgr->count; ++i) if (mgr->reached[i]) n++;
    return n;
}
