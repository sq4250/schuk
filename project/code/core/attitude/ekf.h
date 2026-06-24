#ifndef _ATTITUDE_EKF_H_
#define _ATTITUDE_EKF_H_

#include "matrix.h"

/* 状态: [q0,q1,q2,q3, bias_x,bias_y] — 6 维
 * 量测: [ax,ay,az] 归一化重力 — 3 维
 * 固定维度, 不做通用化 */

typedef struct {
    float q[4];          /* 四元数 {w,x,y,z} */
    float bias[3];       /* 陀螺零偏估计 */
    float P[36];         /* 6×6 协方差 */
    float F[36];         /* 6×6 状态转移 */
    float Q_diag[6];     /* Q 对角线 (6) */
    float H[18];         /* 3×6 量测 Jacobi */
    float R_diag[3];     /* R 对角线 (3) */
    float K[18];         /* 6×3 增益 */

    /* 临时缓冲区 */
    float tmp6x6[36];
    float tmp3x3[9];
    float tmp6x3[18];
    float tmp3x6[18];
    float tmp6x1[6];
    float tmp3x1[3];

    float dt;            /* 更新周期 (s) */
    float q_noise;       /* 四元数过程噪声 */
    float bias_noise;    /* 零偏随机游走噪声 */
    float acc_r;         /* 加速度计量测噪声 */
    uint8 ok;
} ekf_t;

#ifdef __cplusplus
extern "C" {
#endif

void ekf_init(ekf_t *f, float dt,
              float q_noise, float bias_noise, float acc_r);
void ekf_update(ekf_t *f,
                float gx, float gy, float gz,
                float ax, float ay, float az);

#ifdef __cplusplus
}
#endif

#endif
