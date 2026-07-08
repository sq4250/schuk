#pragma once

#include "zf_common_typedef.h"

/* ═══════════════════════════════════════════════════════════
 *  UMV-SO(3) 姿态滤波器
 *
 *  论文: Shaaban et al., "MARG Sensor-Based Attitude
 *  Estimation on SO(3) Under Unknown External Acceleration",
 *  IEEE Control Systems Letters, 2023.
 *
 *  核心思想: 外部加速度作为未知输入 (unknown input) 估计,
 *  不占状态维数, 不需要 Markov 建模。
 *  姿态在 SO(3) 流形上用乘法校正 (exp map)。
 *
 *  状态:   R ∈ SO(3) (3×3 旋转矩阵, body→world)
 *  偏置:   b ∈ R³   (陀螺零偏, 仅 bx/by 在线估计)
 *
 *  量测模型:
 *    y = R^T · g_world + D · a_ext + v
 *    D = [[1,0],[0,1],[0,0]]^T  → 仅 X/Y 被外部加速度污染
 *
 *  三步更新:
 *    1. Predict:  R̂ = R ⊗ exp(ω·dt)
 *    2. Estimate: â_ext = M · (y - h(R̂))
 *    3. Correct:  R = R̂ ⊗ exp(K · y_clean)
 * ═══════════════════════════════════════════════════════════ */

#define SO3_N 5   /* 误差状态: δθ(3) + bias(2) */

typedef struct {
    float R[9];               /* 3×3 旋转矩阵 (body→world) */
    float bias[3];            /* 陀螺零偏 (rad/s) */

    float P[SO3_N * SO3_N];   /* 5×5 协方差 */
    float Q_diag[SO3_N];       /* 过程噪声 */
    float R_diag[3];           /* 量测噪声 (m/s²)² */
    float K[SO3_N * 3];        /* 5×3 Kalman 增益 */

    /* 临时矩阵 */
    float t55a[SO3_N * SO3_N]; /* 5×5 */
    float t55b[SO3_N * SO3_N]; /* 5×5 */
    float t53[SO3_N * 3];      /* 5×3 */
    float t35[3 * SO3_N];      /* 3×5 */
    float t33[9];              /* 3×3 */
    float S_inv[9];            /* 3×3 */

    /* 参数 */
    float dt;
    float q_noise;
    float bias_noise;
    float acc_r;
    float a_ext[2];           /* UMV 估计的外部加速度 (X/Y, m/s²) */

    uint16 startup_cnt;
    uint8  ok;
} so3_ekf_t;

#ifdef __cplusplus
extern "C" {
#endif

void so3_ekf_init(so3_ekf_t *f, float dt, float q_noise, float bias_noise, float acc_r);
void so3_ekf_update(so3_ekf_t *f, float gx, float gy, float gz,
                    float ax, float ay, float az);

#ifdef __cplusplus
}
#endif
