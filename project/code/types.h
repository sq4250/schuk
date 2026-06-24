#pragma once

#include "zf_common_typedef.h"

typedef struct { float w, x, y, z; } quat_t;

typedef struct { float x, y; } vec2f_t;

typedef struct {
    quat_t q;
    float body_roll_rate, body_pitch_rate, body_yaw_rate;
    float height;
} nav_state_t;

typedef struct {
    float world_x, world_y;
    float world_vx, world_vy;
    float world_ax, world_ay;
} drone_world_state_t;
