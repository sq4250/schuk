#pragma once

#include "core/linalg/matrix.h"

typedef struct {
    float q[4];
    float bias[3];
    float P[36];
    float F[36];
    float Q_diag[6];
    float H[18];
    float R_diag[3];
    float K[18];
    float tmp6x6[36], tmp3x3[9], tmp6x3[18], tmp3x6[18], tmp6x1[6], tmp3x1[3], S_inv[9];
    float dt;
    float q_noise, bias_noise, acc_r;
    float acc_dir_thresh;   /* |acc_norm - h_pred| 方向门控阈值(rad) */
    float innov_norm;       /* 最新 |acc_norm - h_pred| (rad), 调试用 */
    uint16 gate_cnt;        /* 门控连续触发计数 */
    uint8  gate_trig;       /* 本周期方向门控是否触发 (0/1) */
    uint8  ok;
} ekf_t;

#ifdef __cplusplus
extern "C" {
#endif

void ekf_init(ekf_t *f, float dt, float q_noise, float bias_noise, float acc_r,
              float acc_dir_thresh);
void ekf_update(ekf_t *f, float gx, float gy, float gz, float ax, float ay, float az);

#ifdef __cplusplus
}
#endif
