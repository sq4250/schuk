#pragma once
#include "types.h"

/* ═══════════════════════════════════════════════════════
 *  TD 跟踪微分器 — 视觉观测 → 机体系位置+速度
 *  输入: body_fwd/left (视觉 ground 系=机体系水平投影)
 *  输出: body_fwd/left, body_vf/vl
 *  不依赖 yaw
 * ═══════════════════════════════════════════════════════ */

void ab_vel_init(void);
void ab_vel_tick(void);    /* 1kHz 超时计数, bearing_update 调用 */
void ab_vel_update(float body_fwd, float body_left);
void ab_vel_sync_params(void);  /* GCS 参数同步: PID_AB_TD_R, PID_AB_TD_H0 */
const drone_world_state_t *ab_vel_get(void);
