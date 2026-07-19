/**
 * beacon_fov_check.h — FOV地面多边形 (world系) + 点在多边形内
 *
 * body 4角像素→ground → RotZ(yaw)+car_world → world 四边形
 */
#pragma once
#include "zf_common_typedef.h"

void fov_init(void);

void fov_update(const float R_c2b[9], const float L[9], const float p_lvl[3],
                float h_cm, float v_fwd, float v_left,
                float car_n, float car_w, float yaw);

/* world点 (north, west, cm) 是否在 FOV 多边形内 */
bool fov_contains(float wn, float ww);
