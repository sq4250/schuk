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
    uint8 ok;
} ekf_t;

#ifdef __cplusplus
extern "C" {
#endif

void ekf_init(ekf_t *f, float dt, float q_noise, float bias_noise, float acc_r);
void ekf_update(ekf_t *f, float gx, float gy, float gz, float ax, float ay, float az);

#ifdef __cplusplus
}
#endif
