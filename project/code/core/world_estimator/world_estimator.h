#pragma once

#include "types.h"

/* ═══════════════════════════════════════════════════════════════
 *  飞机世界水平位置 Kalman filter (2 路独立)
 *
 *  模型: 恒加速度 + 加速度偏置随机游走
 *    x = [pos(cm), vel(cm/s), bias(cm/s²)]^T
 *
 *  predict: IMU 水平加速度 (world 系) 驱动, 1kHz
 *  update:  视觉位置观测 (V 中心 → world), ~50Hz
 * ═══════════════════════════════════════════════════════════════ */

void world_est_init(void);

/* 预测步 (1kHz): q[4]=姿态(仅取roll/pitch), acc[3]=机体加速度 (g),
 *   yaw=航向估计(rad).  先leveling去roll/pitch, 再yaw转world, 减bias积分 */
void world_est_predict(float dt, const float q[4], const float acc[3], float yaw);

/* 位置修正: 视觉观测 (north, west, cm), R=量测噪声方差 (cm²) */
void world_est_update_position(float north, float west, float R);

/* 小车世界状态 */
void world_est_set_car(float wx, float wy, float ax, float ay);
const drone_world_state_t *world_est_get_car(void);

/* 飞机滤波状态 */
const drone_world_state_t *world_est_get(void);

float world_est_acc_north(void);
float world_est_acc_west(void);
float world_est_acc_fwd(void);
float world_est_acc_left(void);
