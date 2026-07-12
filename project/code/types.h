#pragma once

#include "zf_common_typedef.h"

typedef struct { float w, x, y, z; } quat_t;
typedef struct { float x, y; } vec2f_t;
typedef struct { int16 x, y; } vec2i16_t;

typedef struct {
    float world_n, world_w;     /* 世界系位置 (cm) */
    float world_vn, world_vw;   /* 世界系速度 (cm/s) */
    float world_an, world_aw;   /* 世界系加速度偏置 (cm/s²) */
    float body_fwd, body_left;  /* 机体系位置 (cm, 前/左) */
    float body_vf, body_vl;     /* 机体系速度 (cm/s, 前/左) */
} drone_world_state_t;
