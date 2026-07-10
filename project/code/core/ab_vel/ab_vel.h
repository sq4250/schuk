#pragma once
#include "types.h"

/* ═══════════════════════════════════════════════════════
 *  α-β 滤波器 — 视觉观测 → 机体系位置+速度
 *  输入: body_fwd/left (视觉 ground 系=机体系水平投影)
 *  输出: body_fwd/left, body_vf/vl
 *  不依赖 yaw
 * ═══════════════════════════════════════════════════════ */

void ab_vel_init(void);
void ab_vel_update(float body_fwd, float body_left, uint8 has_obs, float dt);
const drone_world_state_t *ab_vel_get(void);
