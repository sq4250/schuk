#include "world_estimator.h"
#include "core/filter/filter.h"
#include "config.h"
#include <string.h>

static drone_world_state_t s_car, s_drone;
static bool           s_car_ok;
static filter_bw2_t   s_bw2_x, s_bw2_y;
static filter_ab_t    s_ab_x, s_ab_y;

void world_est_init(void) {
    s_car_ok = false;
    memset(&s_drone, 0, sizeof(s_drone));

    float fs = 1000.0f / VISION_DT;
    float dt = VISION_DT / 1000.0f;
    filter_bw2_init(&s_bw2_x, fs, VISION_BW2_FC);
    filter_bw2_init(&s_bw2_y, fs, VISION_BW2_FC);
    filter_ab_init(&s_ab_x, VISION_AB_ALPHA, VISION_AB_BETA, dt);
    filter_ab_init(&s_ab_y, VISION_AB_ALPHA, VISION_AB_BETA, dt);
}

void world_est_set_car(float wx, float wy, float ax, float ay) {
    s_car.world_x = wx; s_car.world_y = wy;
    s_car.world_ax = ax; s_car.world_ay = ay;
    s_car_ok = true;
}

const drone_world_state_t *world_est_get_car(void) { return s_car_ok ? &s_car : NULL; }

void world_est_set_position(float wx, float wy) {
    wx = filter_bw2_calc(&s_bw2_x, wx);
    wy = filter_bw2_calc(&s_bw2_y, wy);
    s_drone.world_x  = filter_ab_calc(&s_ab_x, wx);
    s_drone.world_y  = filter_ab_calc(&s_ab_y, wy);
    s_drone.world_vx = s_ab_x.vel;
    s_drone.world_vy = s_ab_y.vel;
}

const drone_world_state_t *world_est_get(void) { return &s_drone; }

void world_est_stop(void) { s_drone.world_vx = s_drone.world_vy = 0; }
