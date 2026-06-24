#pragma once

#include "types.h"

/* 相机安装: 沿-Z俯拍, 图像上=机体前(+X), 图像右=机体左(+Y) */

/* 姿态四元数 → 水平化矩阵 (消 roll/pitch, 保留 yaw) */
void leveling_matrix_from_quat(float M[9], const quat_t *q);

/* 像素(相对图像中心) → ground 系 (out[0]=前cm, out[1]=左cm) */
void pixel_to_ground(float out_cm[2], const float M[9], float px, float py, float h);

/* ground(前,左) → 世界 NWU(北,西), yaw 绕 Z 轴 */
void ground_to_world(float *north_cm, float *west_cm,
                     float forward_cm, float left_cm, float yaw_rad);
