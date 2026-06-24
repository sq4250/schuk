#pragma once

#include "types.h"

void leveling_matrix_from_quat(float M[9], const quat_t *q);
void pixel_to_ground(float out[2], const float M[9], float px, float py, float h);
void ground_to_world(float *wx, float *wy, float gx, float gy, float yaw);
