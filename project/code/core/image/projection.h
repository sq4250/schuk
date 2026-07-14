#pragma once

#include "types.h"

/* ═══════════════════════════════════════════════════════════════
 *  cam系视线 → ground → world 投影
 *
 *  CYT2 直传原始像素坐标, CYT4 本地做 pixel → cam ray (鱼眼).
 *  只传 (rx,ry) 两个 float, rz = +√(1-rx²-ry²) (恒正, cam +Z=光轴指向场景).
 *
 *  每帧预计算 (1次): L = M · R_c2b, p_lvl = M · p_cam
 *
 *  约定全项目 NWU/FLU
 * ═══════════════════════════════════════════════════════════════ */

/* 像素坐标 → cam系视线向量 (鱼眼模型, rx/ry)
 *   px,py = 以图像中心为原点的像素偏移 */
void pixel_to_ray_vec(float px, float py, float *rx, float *ry);

/* 姿态四元数 → 水平化矩阵 (消 roll/pitch, 保留 yaw) */
void leveling_matrix_from_quat(float M[9], const quat_t *q);

/* cam视线 → ground (通常用 ray2_to_ground, rz自动重建) */
void ray_to_ground(float out_cm[2],
                   const float L[9], const float p_lvl[3],
                   float rx, float ry, float rz, float h_cm);

/* cam视线 → ground (rz = +√(1-rx²-ry²) 自动重建) */
void ray2_to_ground(float out_cm[2],
                    const float L[9], const float p_lvl[3],
                    float rx, float ry, float h_cm);

/* ground(前,左) → world NWU(北,西), yaw 绕 Z 轴 */
void ground_to_world(float *north_cm, float *west_cm,
                     float forward_cm, float left_cm, float yaw_rad);

/* world NWU(北,西) → ground(前,左), yaw 绕 Z 轴 (逆变换) */
void world_to_ground(float *forward_cm, float *left_cm,
                     float north_cm, float west_cm, float yaw_rad);
