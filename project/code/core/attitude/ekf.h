#pragma once

#include "core/linalg/matrix.h"

/* ═══════════════════════════════════════════════════════════
 *  经典 4 态四元数 EKF (3-DOF 姿态)
 *
 *  状态:  q = [w, x, y, z]  body→world (NWU)
 *  控制:  gyro ω (rad/s) 直接积分, 不估计零偏
 *  测量:  加速度计归一化方向 → 重力矢量 (world 系)
 * ═══════════════════════════════════════════════════════════ */

typedef struct {
    float q[4];           /* 四元数 w,x,y,z */
    float P[16];          /* 4×4 协方差 */
    float F[16];          /* 4×4 状态转移 */
    float H[12];          /* 3×4 雅可比 */
    float K[12];          /* 4×3 卡尔曼增益 */
    float Q_diag[4];      /* 过程噪声 */
    float R_diag[3];      /* 量测噪声 */
    float tmp4x4[16];     /* 临时 */
    float tmp3x3[9];
    float tmp3x4[12];
    float tmp4x3[12];
    float S_inv[9];
    float dt;
    float q_noise, acc_r;
    uint8  ok;
} ekf_t;

#ifdef __cplusplus
extern "C" {
#endif

void ekf_init(ekf_t *f, float dt, float q_noise, float acc_r);
void ekf_update(ekf_t *f,
                float gx, float gy, float gz,
                float ax, float ay, float az);

#ifdef __cplusplus
}
#endif
