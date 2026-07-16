#pragma once

#include "zf_common_typedef.h"

#define car_clamp(x, lo, hi)  ((x) < (lo) ? (lo) : ((x) > (hi) ? (hi) : (x)))

float car_wrap_pi(float rad);
float car_bicycle_curvature(float v, float delta, float inv_wheelbase);

/* 线段 prev→next 是否穿过以 (tx,ty) 为圆心 tol 为半径的圆 */
bool car_check_hit(float px, float py, float nx, float ny,
                   float tx, float ty, float tol);
