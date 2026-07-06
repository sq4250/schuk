#pragma once

#include "zf_common_typedef.h"

/* ═══════════════════════════════════════════════════════════════
 *  1D 线性 Kalman filter: 世界航向 (NWU, rad, 北零顺时)
 *
 *  predict: gyro → 世界 Z 角速度 → 积分
 *  correct: 视觉 + 小车回传 → 绝对观测
 * ═══════════════════════════════════════════════════════════════ */

void yaw_est_init(void);

/* 预测步 (1kHz): body gyro → 世界 Z 分量积分
 *   q[4] = 姿态四元数 (w,x,y,z), body→world
 *   g[3] = 机体角速度 (gyro_x, gyro_y, gyro_z), rad/s */
void yaw_est_predict(const float q[4], const float g[3]);

/* 修正步: 融合绝对航向观测 */
void  yaw_est_correct(float yaw_obs);

float yaw_est_get(void);
float yaw_est_last_obs(void);
float yaw_est_wz(void);        /* world-Z 角速度 (rad/s) */
uint8 yaw_est_has_obs(void);
