#pragma once

#include "core/linalg/matrix.h"

/* ═══════════════════════════════════════════════════════════
 *  状态增广 EKF (8 状态)
 *
 *  x = [q0, q1, q2, q3,  bx, by,  ax_ext, ay_ext]^T
 *       └─ 姿态四元数 ─┘  └偏置┘  └─ 外部加速度(m/s²)─┘
 *
 *  量测:  z = GRAVITY_MSS · g_dir(q) + [ax_ext, ay_ext, 0]^T
 *
 *  ax_ext / ay_ext 用一阶 Markov 过程建模,
 *  使滤波器能将加速度偏差归因于外部加速度而非姿态误差。
 * ═══════════════════════════════════════════════════════════ */

#define EKF_N 8

typedef struct {
    /* ── 状态 ── */
    float q[4];           /* 姿态四元数 (body→world) */
    float bias[3];        /* 陀螺零偏 (rad/s), bias[2] 固定 */
    float a_ext[3];       /* 外部加速度 (m/s²), a_ext[2] 固定为 0 */

    /* ── 协方差 & 系统矩阵 ── */
    float P[EKF_N * EKF_N];      /* 8×8 */
    float Q_diag[EKF_N];          /* 过程噪声对角 */
    float R_diag[3];              /* 量测噪声对角 (m/s²)² */

    /* 临时矩阵 (避免栈上大数组) */
    float F[EKF_N * EKF_N];       /* 8×8 状态转移 */
    float H[3 * EKF_N];           /* 3×8 量测 Jacobi */
    float K[EKF_N * 3];           /* 8×3 Kalman 增益 */
    float t88a[EKF_N * EKF_N];    /* 8×8 临时 */
    float t88b[EKF_N * EKF_N];    /* 8×8 临时 */
    float t83a[EKF_N * 3];        /* 8×3 临时 (HT) */
    float t83b[EKF_N * 3];        /* 8×3 临时 (PHt) */
    float t38[3 * EKF_N];         /* 3×8 临时 (HP) */
    float t33[9];                 /* 3×3 临时 (S) */
    float S_inv[9];               /* 3×3 (inv S) */

    /* ── 预计算常量 ── */
    float dt;
    float hdt;            /* 0.5 * dt */
    float a_alpha;        /* 1 - a_beta * dt, Markov 衰减因子 */

    /* ── 噪声参数 ── */
    float q_noise;
    float bias_noise;
    float acc_r;
    float a_noise;

    /* ── 启动加速 ── */
    uint16 startup_cnt;   /* 上电后步数, 前 N 步放宽四元数增益 */

    uint8 ok;
} ekf_t;

#ifdef __cplusplus
extern "C" {
#endif

void ekf_init(ekf_t *f, float dt, float q_noise, float bias_noise, float acc_r,
              float a_noise, float a_beta);
void ekf_update(ekf_t *f, float gx, float gy, float gz, float ax, float ay, float az);

#ifdef __cplusplus
}
#endif
