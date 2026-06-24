#include "linalg.h"
#include "matrix.h"
#include <math.h>

void linalg_rot_from_euler(float R[9], float r, float p, float y) {
    float cp = cosf(p), sp = sinf(p);
    float cr = cosf(r), sr = sinf(r);
    float cy = cosf(y), sy = sinf(y);

    R[0] =  cp * cy;  R[1] = sr*sp*cy - cr*sy;  R[2] = cr*sp*cy + sr*sy;
    R[3] =  cp * sy;  R[4] = sr*sp*sy + cr*cy;  R[5] = cr*sp*sy - sr*cy;
    R[6] = -sp;       R[7] = sr * cp;           R[8] = cr * cp;
}

void linalg_rot_apply(const float R[9], const float v[3], float out[3]) {
    arm_matrix_instance_f32 mR, mV, mO;
    arm_mat_init_f32(&mR, 3, 3, (float *)R);
    arm_mat_init_f32(&mV, 3, 1, (float *)v);
    arm_mat_init_f32(&mO, 3, 1, out);
    arm_mat_mult_f32(&mR, &mV, &mO);
}

void linalg_mat_mul(const float A[9], const float B[9], float C[9]) {
    arm_matrix_instance_f32 mA, mB, mC;
    arm_mat_init_f32(&mA, 3, 3, (float *)A);
    arm_mat_init_f32(&mB, 3, 3, (float *)B);
    arm_mat_init_f32(&mC, 3, 3, C);
    arm_mat_mult_f32(&mA, &mB, &mC);
}

void linalg_mat_transpose(const float A[9], float B[9]) {
    arm_matrix_instance_f32 mA, mB;
    arm_mat_init_f32(&mA, 3, 3, (float *)A);
    arm_mat_init_f32(&mB, 3, 3, B);
    arm_mat_trans_f32(&mA, &mB);
}
