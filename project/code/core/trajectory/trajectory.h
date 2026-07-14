#pragma once

#include "zf_common_typedef.h"

/* ═══════════════════════════════════════════════════
 *  轨迹规划器 — 梯形速度剖面 (纯开环)
 *
 *  给定起点和目标点, 规划沿线速度剖面.
 *  轨迹按时间推进虚拟位置, 不依赖实际位置反馈.
 *  实际位置跟踪由车端 PD 控制器完成.
 *
 *  使用方式:
 *    1. traj_set_target(start_n, start_w, target_n, target_w)
 *    2. traj_update(dt, &vn, &vw) 每帧更新
 *    3. traj_done() 检查是否到达
 * ═══════════════════════════════════════════════════ */

void  traj_init(void);
void  traj_set_target(float start_n, float start_w, float target_n, float target_w);
void  traj_update(float dt, float *vn, float *vw);
uint8 traj_done(void);
uint8 traj_phase(void);  /* 0=IDLE 1=ACCEL 2=CRUISE 3=DECEL 4=DONE */

float traj_get_v_max(void);
void  traj_set_v_max(float v);
float traj_get_accel(void);
void  traj_set_accel(float a);
void  traj_get_accel_nw(float *an, float *aw);  /* 当前规划加速度 (world NWU cm/s²) */
void  traj_get_vel_nw(float *vn, float *vw);    /* 当前规划速度 (world NWU cm/s) */
