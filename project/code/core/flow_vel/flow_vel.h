#pragma once

#include "zf_common_typedef.h"

/* ═══════════════════════════════════════════════════
 *  光流法速度估计
 *
 *  角速度域 CTU 补偿 → ray2_to_ground 投影 → 帧间差分 → BW2
 *
 *  用法:
 *    flow_vel_init(R_c2b, bw2_fc)
 *    每帧: flow_vel_update_corr(crx, cry, gyro_body, dt, &crx_c, &cry_c)
 *         → 拿补偿后的 crx_c/cry_c 走 ray2_to_ground 投影
 *         → flow_vel_feed(v_fwd, v_left) 喂入地面速度
 *         → flow_vel_get(&vf, &vl)
 * ═══════════════════════════════════════════════════ */

void flow_vel_init(const float R_c2b[9], float bw2_fc);
void flow_vel_set_fc(float fc);

/* CTU 角度补偿: 输入 crx/cry → 输出补偿后的 crx_c/cry_c */
void flow_vel_correct(float crx, float cry, const float gyro_body[3], float dt,
                      float *crx_corr, float *cry_corr);

/* 喂入地面投影后的位置 (vc_fwd/vc_left), 帧间差分 → BW2 */
void flow_vel_feed(float v_fwd, float v_left, float dt);

void flow_vel_get(float *vf, float *vl);
