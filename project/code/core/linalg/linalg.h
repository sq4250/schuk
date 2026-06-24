#pragma once

/* ── 3×3 矩阵 (列主序: M[i+3*j] = i行j列), 向量 float[3] */

/* 旋转: Rz(yaw)·Ry(pitch)·Rx(roll) */
void linalg_rot_from_euler(float R[9], float roll_rad, float pitch_rad, float yaw_rad);

/* R(3×3) × v(3) → out(3) */
void linalg_rot_apply(const float R[9], const float v[3], float out[3]);

/* C(3×3) = A(3×3) × B(3×3) */
void linalg_mat_mul(const float A[9], const float B[9], float C[9]);

/* B(3×3) = A(3×3)^T */
void linalg_mat_transpose(const float A[9], float B[9]);
