#include "car_utils.h"
#include "utils/phys_const.h"
#include <math.h>

float car_wrap_pi(float rad) {
    while (rad >  PI_F) rad -= 2.0f * PI_F;
    while (rad < -PI_F) rad += 2.0f * PI_F;
    return rad;
}

float car_bicycle_curvature(float v, float delta, float inv_wheelbase) {
    return v * tanf(delta) * inv_wheelbase;
}

bool car_check_hit(float px, float py, float nx, float ny,
                   float tx, float ty, float tol) {
    if ((nx - tx) * (nx - tx) + (ny - ty) * (ny - ty) < tol * tol) return true;

    float abx = nx - px, aby = ny - py;
    float ab2 = abx * abx + aby * aby;
    if (ab2 < 1e-12f) return false;

    float t = ((tx - px) * abx + (ty - py) * aby) / ab2;
    t = car_clamp(t, 0.0f, 1.0f);
    float cx = px + t * abx, cy = py + t * aby;
    return (tx - cx) * (tx - cx) + (ty - cy) * (ty - cy) < tol * tol;
}
