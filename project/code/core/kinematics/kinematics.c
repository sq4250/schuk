#include "kinematics.h"
#include "core/car_utils/car_utils.h"
#include "config.h"
#include <math.h>

void car_kinematics_step(vst_state_t *s, float a_long, float omega) {
    s->v     += car_clamp(a_long, -CAR_A_LONG_MAX, CAR_A_LONG_MAX) * CAR_CTRL_DT;
    s->delta += car_clamp(omega, -CAR_OMEGA_DELTA_MAX, CAR_OMEGA_DELTA_MAX) * CAR_CTRL_DT;

    s->v     = car_clamp(s->v,    0.0f,            CAR_V_MAX);
    s->delta = car_clamp(s->delta, -CAR_DELTA_MAX,  CAR_DELTA_MAX);

    s->theta += car_bicycle_curvature(s->v, s->delta, CAR_INV_WHEELBASE) * CAR_CTRL_DT;
    s->x     += s->v * cosf(s->theta) * CAR_CTRL_DT;
    s->y     += s->v * sinf(s->theta) * CAR_CTRL_DT;
}

void car_world_to_body_8d(float out[8], const vst_state_t *s,
                          const waypoint_t *g1, const waypoint_t *g2,
                          const waypoint_t *g3) {
    float ct = cosf(s->theta), st = sinf(s->theta);
    float dx1 = g1->x - s->x, dy1 = g1->y - s->y;
    float dx2 = g2->x - s->x, dy2 = g2->y - s->y;
    float dx3 = g3->x - s->x, dy3 = g3->y - s->y;
    out[0] = s->v;  out[1] = s->delta;
    out[2] = dx1 * ct + dy1 * st;  out[3] = -dx1 * st + dy1 * ct;
    out[4] = dx2 * ct + dy2 * st;  out[5] = -dx2 * st + dy2 * ct;
    out[6] = dx3 * ct + dy3 * st;  out[7] = -dx3 * st + dy3 * ct;
}
