#pragma once
#include "zf_common_typedef.h"
#include <math.h>

/* ═══════════════════════════════════════════════════════════════
 *  3×3 矩阵 (列主序: M[i+3*j] = i行j列), 向量 float[3]
 * ═══════════════════════════════════════════════════════════════ */

/* 旋转: Rz(yaw)·Ry(pitch)·Rx(roll) */
void linalg_rot_from_euler(float R[9], float roll_rad, float pitch_rad, float yaw_rad);

/* R(3×3) × v(3) → out(3) */
void linalg_rot_apply(const float R[9], const float v[3], float out[3]);

/* C(3×3) = A(3×3) × B(3×3) */
void linalg_mat_mul(const float A[9], const float B[9], float C[9]);

/* B(3×3) = A(3×3)^T */
void linalg_mat_transpose(const float A[9], float B[9]);

/* ═══════════════════════════════════════════════════════════════
 *  相机安装位姿 (6 参数, 机体系 NWU/FLU)
 *
 *  body → J1 → 光轴定位 → J2 → camera sensor
 *
 *    J1:      θ₁    绕 body Z 旋转 (水平方位角, °)
 *             d₁    沿 body Z 平移 (光轴垂足高度, cm)
 *    光轴定位: a     沿 body XY 平面平移 (bodyZ→光轴水平距离, cm)
 *             α     绕 body Y 旋转 (bodyZ 与光轴夹角, °)
 *                    nose=135° 即前倾 45°
 *    J2:      θ₂    绕光轴旋转 (sensor roll, °)
 *             d₂    沿光轴平移 (垂足→sensor, cm)
 *
 *  光轴方向:  z_cam = RotZ(θ₁)·RotY(α)·(0,0,1)^T                (in body)
 *  cam位置:    p_cam = (0,0,d₁) + a·Y' + d₂·z_cam               (in body)
 *                      Y' = RotZ(θ₁)·(0,1,0) = (-sinθ₁, cosθ₁, 0)
 *
 *  旋转:      R_cam→body = RotZ(θ₁)·RotY(α)·RotZ(θ₂)            (ZYZ 欧拉角)
 *             R_body→cam = R_cam→body^T
 *             T_body→cam = [R_body→cam | -R_body→cam·p_cam]
 * ═══════════════════════════════════════════════════════════════ */

typedef struct {
    float theta1_deg;   /* 水平方位角 (°), 0=forward */
    float d1_cm;        /* Z 轴偏移 (cm) */
    float alpha_deg;    /* bodyZ 与光轴夹角 (°), 135=前倾45° */
    float a_cm;         /* 水平距离 (cm), bodyZ→光轴垂足 */
    float theta2_deg;   /* 绕光轴旋转 (°), sensor roll */
    float d2_cm;        /* 沿光轴偏移 (cm), 垂足→sensor */
} dh_camera_t;

/* 相机安装 → body→cam 4×4 齐次矩阵 (列主序, T[col*4+row]) */
void dh_fk_camera(const dh_camera_t *cam, float T_body_to_cam[16]);

/* 从 T_body→cam 提取:
 *   R_cam_to_body[9]:  cam系→body系 旋转
 *   p_cam_in_body[3]:  cam sensor 在 body 系中的位置 (cm) */
void dh_extract_Rp(const float T_body_to_cam[16],
                   float R_cam_to_body[9], float p_cam_in_body[3]);
