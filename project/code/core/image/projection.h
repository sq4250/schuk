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

/* world NWU(北,西) → ground(前,左) — 逆变换 */
void world_to_ground(float *fwd_cm, float *left_cm,
                     float dn_cm, float dw_cm, float yaw_rad);

/* ═══════════════════════════════════════════════════════════════
 *  world → 图像像素 (鱼眼前向投影, 含姿态补偿)
 *
 *  模型: 信标world → 相对车 → leveled系 → +V偏移 → cam系 → pixel
 *
 *  world_n/w : 信标世界位置 NWU (cm)
 *  car_n/w   : 车世界位置 NWU (cm, 来自车端INS)
 *  v_fwd/left: V-shape 在飞机机体系 ground 位置 (cm, 来自视觉)
 *  h_cm      : 飞机距地面高度 (cm)
 *  yaw_rad   : 飞机世界航向 (rad)
 *  q[4]      : 飞机姿态四元数 body→world (仅用于roll/pitch)
 *  R_c2b     : cam→body 旋转矩阵 (3×3 列主序)
 *  p_cam     : cam 在 body 系位置 (cm, 3分量)
 *
 *  out_px/py : 输出像素坐标 (相对图像中心, float)
 *  返回 true 如果信标在相机前方且投影在图像内
 * ═══════════════════════════════════════════════════════════════ */
bool world_to_pixel(float world_n, float world_w,
                    float car_n, float car_w,
                    float v_fwd, float v_left, float h_cm,
                    float yaw_rad, const float q[4],
                    const float R_c2b[9], const float p_cam[3],
                    float *out_px, float *out_py);
