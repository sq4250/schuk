#include "tracker.h"
#include "config.h"
#include <string.h>
#include <math.h>

typedef struct {
    float world_x, world_y;
    bool active;
    uint8  keep_alive;
    uint8  id;
    bool reached;
} TrackPoint;

static TrackPoint pts[TRACKER_MAX_POINTS];
static uint8 next_id;
static bool changed;

static float dist_sq(float x1, float y1, float x2, float y2) {
    float dx = x1 - x2, dy = y1 - y2;
    return dx * dx + dy * dy;
}

void tracker_init(void) {
    memset(pts, 0, sizeof(pts));
    next_id = 1;
    changed = false;
}

void tracker_update(const vec2f_t *detections, uint8 n) {
    if (n > TRACKER_MAX_POINTS) n = TRACKER_MAX_POINTS;

    float match_sq = TRACKER_MATCH_DIST * TRACKER_MATCH_DIST;
    bool matched_new[TRACKER_MAX_POINTS] = {0};
    bool matched_old[TRACKER_MAX_POINTS] = {0};

    for (uint8 i = 0; i < n; i++) {
        int8 best_j = -1;
        float best_d = match_sq;
        for (uint8 j = 0; j < TRACKER_MAX_POINTS; j++) {
            if (!pts[j].active || matched_old[j]) continue;
            float d = dist_sq(detections[i].x, detections[i].y, pts[j].world_x, pts[j].world_y);
            if (d < best_d) { best_d = d; best_j = (int8)j; }
        }
        if (best_j >= 0) {
            pts[best_j].world_x = detections[i].x;
            pts[best_j].world_y = detections[i].y;
            pts[best_j].keep_alive = (uint8)TRACKER_KEEP_ALIVE_LONG;
            pts[best_j].reached = false;
            matched_new[i] = true;
            matched_old[best_j] = true;
        }
    }

    for (uint8 i = 0; i < n; i++) {
        if (matched_new[i]) continue;
        for (uint8 j = 0; j < TRACKER_MAX_POINTS; j++) {
            if (!pts[j].active) {
                pts[j].world_x = detections[i].x;
                pts[j].world_y = detections[i].y;
                pts[j].active = true;
                pts[j].keep_alive = (uint8)TRACKER_KEEP_ALIVE_LONG;
                pts[j].id = next_id++;
                pts[j].reached = false;
                if (next_id == 0) next_id = 1;
                changed = true;
                break;
            }
        }
    }

    for (uint8 j = 0; j < TRACKER_MAX_POINTS; j++) {
        if (!pts[j].active || matched_old[j]) continue;
        if (pts[j].reached && pts[j].keep_alive > TRACKER_KEEP_ALIVE_FAST)
            pts[j].keep_alive = (uint8)TRACKER_KEEP_ALIVE_FAST;
        if (pts[j].keep_alive > 0) pts[j].keep_alive--;
        if (pts[j].keep_alive == 0) { pts[j].active = false; changed = true; }
    }
}

static int8 nearest_to(float ref_wx, float ref_wy) {
    int8 best = -1; float best_d = 1e20f;
    for (uint8 j = 0; j < TRACKER_MAX_POINTS; j++) {
        if (!pts[j].active) continue;
        float d = dist_sq(ref_wx, ref_wy, pts[j].world_x, pts[j].world_y);
        if (d < best_d) { best_d = d; best = (int8)j; }
    }
    return best;
}

bool tracker_get_cur(vec2f_t *out, float ref_wx, float ref_wy) {
    int8 idx = nearest_to(ref_wx, ref_wy);
    if (idx < 0) return false;
    out->x = pts[idx].world_x; out->y = pts[idx].world_y;
    if (dist_sq(ref_wx, ref_wy, pts[idx].world_x, pts[idx].world_y)
        < TRACKER_REACH_DIST * TRACKER_REACH_DIST)
        pts[idx].reached = true;
    return true;
}

bool tracker_get_nxt(vec2f_t *out, float ref_wx, float ref_wy) {
    int8 cur = nearest_to(ref_wx, ref_wy);
    if (cur < 0) return false;
    pts[cur].active = false;
    int8 nxt = nearest_to(ref_wx, ref_wy);
    pts[cur].active = true;
    if (nxt < 0) return false;
    out->x = pts[nxt].world_x; out->y = pts[nxt].world_y;
    return true;
}

bool tracker_has_target(void) {
    for (uint8 j = 0; j < TRACKER_MAX_POINTS; j++)
        if (pts[j].active) return true;
    return false;
}
