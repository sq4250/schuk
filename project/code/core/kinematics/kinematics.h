#pragma once

#include "core/car_state.h"

/* MCU 单步推进 (20Hz, 3-clamp) — Euler 积分 dt = CAR_CTRL_DT */
void car_kinematics_step(vst_state_t *s, float a_long, float omega);

/* 世界→车体 8D 变换: [v,δ, dx1,dy1, dx2,dy2, dx3,dy3] (SI 单位)
   与训练完全一致的变换: dx' = dx·cosθ + dy·sinθ, dy' = -dx·sinθ + dy·cosθ */
void car_world_to_body_8d(float out[8], const vst_state_t *s,
                          const waypoint_t *g1, const waypoint_t *g2,
                          const waypoint_t *g3);
