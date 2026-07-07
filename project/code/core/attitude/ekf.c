#include "ekf.h"
#include "config.h"
#include <math.h>
#include <string.h>

static inline float rsqrt(float x) {
    float y = x;
    long i = *(long *)&y;
    i = 0x5f375a86 - (i >> 1);
    y = *(float *)&i;
    y *= 1.5f - 0.5f * x * y * y;
    return y;
}

static void set_eye(float *m, int n) {
    memset(m, 0, sizeof(float) * n * n);
    for (int i = 0; i < n; i++) m[i * n + i] = 1.0f;
}

/* ═══════════════════════════════════════════════════════════
 *  init
 * ═══════════════════════════════════════════════════════════ */

void ekf_init(ekf_t *f, float dt, float q_noise, float acc_r) {
    memset(f, 0, sizeof(*f));
    f->dt      = dt;
    f->q_noise = q_noise;
    f->acc_r   = acc_r;

    f->q[0] = 1.0f;  /* w=1, 初始水平朝北 */

    set_eye(f->P, 4);
    for (int i = 0; i < 4; i++) f->P[i * 4 + i] = ATT_EKF_P0_Q;

    f->Q_diag[0] = q_noise;  f->Q_diag[1] = q_noise;
    f->Q_diag[2] = q_noise;  f->Q_diag[3] = q_noise;

    f->R_diag[0] = acc_r;  f->R_diag[1] = acc_r;  f->R_diag[2] = acc_r;

    f->ok = 1;
}

/* ═══════════════════════════════════════════════════════════
 *  update — 最经典的陀螺预测 + 加速度计修正
 * ═══════════════════════════════════════════════════════════ */

void ekf_update(ekf_t *f,
                float wx, float wy, float wz,
                float ax, float ay, float az) {
    if (!f || !f->ok) return;

    float dt  = f->dt;
    float q0 = f->q[0], q1 = f->q[1], q2 = f->q[2], q3 = f->q[3];

    /* ── 1. 陀螺预测: q += 0.5·dt·Ω(ω)·q, 后归一化 ── */
    {
        float hdt = 0.5f * dt;
        float q0n = q0 + hdt * (-q1*wx - q2*wy - q3*wz);
        float q1n = q1 + hdt * ( q0*wx + q2*wz - q3*wy);
        float q2n = q2 + hdt * ( q0*wy - q1*wz + q3*wx);
        float q3n = q3 + hdt * ( q0*wz + q1*wy - q2*wx);
        float inv = rsqrt(q0n*q0n + q1n*q1n + q2n*q2n + q3n*q3n);
        q0 = q0n * inv;  q1 = q1n * inv;
        q2 = q2n * inv;  q3 = q3n * inv;
    }

    /* ── 2. F = I + 0.5·dt·Ω(ω) (线性化于预测后四元数) ── */
    {
        float h = 0.5f * dt;
        set_eye(f->F, 4);

        mat_t F; mat_init(&F, 4, 4, f->F);
        F.data[0 * 4 + 1] = -h * wx;  F.data[0 * 4 + 2] = -h * wy;  F.data[0 * 4 + 3] = -h * wz;
        F.data[1 * 4 + 0] =  h * wx;  F.data[1 * 4 + 2] =  h * wz;  F.data[1 * 4 + 3] = -h * wy;
        F.data[2 * 4 + 0] =  h * wy;  F.data[2 * 4 + 1] = -h * wz;  F.data[2 * 4 + 3] =  h * wx;
        F.data[3 * 4 + 0] =  h * wz;  F.data[3 * 4 + 1] =  h * wy;  F.data[3 * 4 + 2] = -h * wx;
    }

    /* ── 3. P = F·P·F' + Q·dt ── */
    {
        mat_t F;  mat_init(&F,  4, 4, f->F);
        mat_t P;  mat_init(&P,  4, 4, f->P);
        mat_t T1; mat_init(&T1, 4, 4, f->tmp4x4);
        float ft_buf[16] = {0};
        mat_t FT; mat_init(&FT, 4, 4, ft_buf);
        mat_trans(&F, &FT);
        mat_mul(&F, &P, &T1);
        mat_mul(&T1, &FT, &P);
        for (int i = 0; i < 4; i++) P.data[i * 4 + i] += f->Q_diag[i] * dt;
    }

    /* ── 4. 加速度计修正 — 重力方向观测 ── */
    {
        /* g_pred_body = R_body→world第三行 = body系中世界Z方向 (g)
         * 静置时 |g_pred|=1g, acc≈g_pred */
        float h0 = 2.0f * (q1*q3 - q0*q2);
        float h1 = 2.0f * (q0*q1 + q2*q3);
        float h2 = q0*q0 - q1*q1 - q2*q2 + q3*q3;

        /* 新息 = acc_raw − g_pred (g, body系) */
        float y0 = ax - h0, y1 = ay - h1, y2 = az - h2;

        /* H = ∂(g_pred)/∂q (g/rad) */
        {
            mat_t H; mat_init(&H, 3, 4, f->H);
            memset(f->H, 0, sizeof(f->H));
            H.data[0 * 4 + 0] = -2.0f * q2;  H.data[0 * 4 + 1] =  2.0f * q3;
            H.data[0 * 4 + 2] = -2.0f * q0;  H.data[0 * 4 + 3] =  2.0f * q1;
            H.data[1 * 4 + 0] =  2.0f * q1;  H.data[1 * 4 + 1] =  2.0f * q0;
            H.data[1 * 4 + 2] =  2.0f * q3;  H.data[1 * 4 + 3] =  2.0f * q2;
            H.data[2 * 4 + 0] =  2.0f * q0;  H.data[2 * 4 + 1] = -2.0f * q1;
            H.data[2 * 4 + 2] = -2.0f * q2;  H.data[2 * 4 + 3] =  2.0f * q3;
        }

        /* S = H·P·H' + R·I₃  (g²) */
        mat_t P;   mat_init(&P,  4, 4, f->P);
        mat_t H;   mat_init(&H,  3, 4, f->H);
        mat_t HT;  mat_init(&HT, 4, 3, f->tmp4x3);
        mat_t PHt; mat_init(&PHt,4, 3, f->tmp3x4);
        mat_t S;   mat_init(&S,  3, 3, f->tmp3x3);

        mat_trans(&H, &HT);
        mat_mul(&P, &HT, &PHt);
        mat_mul(&H, &PHt, &S);
        S.data[0] += f->R_diag[0];
        S.data[4] += f->R_diag[1];
        S.data[8] += f->R_diag[2];

        /* S⁻¹ */
        mat_t Sinv; mat_init(&Sinv, 3, 3, f->S_inv);
        if (mat_inv(&S, &Sinv) != 0) goto done;

        /* χ² 自适应: d² = y'·S⁻¹·y, α = 1/max(1,d²)
         * P小→S≈R→d²大→α小(抑制); P大→S大→d²小→α≈1(全增益) */
        float d2 = y0*(Sinv.data[0]*y0 + Sinv.data[1]*y1 + Sinv.data[2]*y2)
                + y1*(Sinv.data[3]*y0 + Sinv.data[4]*y1 + Sinv.data[5]*y2)
                + y2*(Sinv.data[6]*y0 + Sinv.data[7]*y1 + Sinv.data[8]*y2);
        float alpha = 1.0f / (d2 > 1.0f ? d2 : 1.0f);

        /* K = P·H'·S⁻¹ */
        mat_t K; mat_init(&K, 4, 3, f->K);
        mat_mul(&PHt, &Sinv, &K);

        /* 状态修正 (乘 α) */
        float dq[4];
        dq[0] = alpha * (K.data[0*3+0]*y0 + K.data[0*3+1]*y1 + K.data[0*3+2]*y2);
        dq[1] = alpha * (K.data[1*3+0]*y0 + K.data[1*3+1]*y1 + K.data[1*3+2]*y2);
        dq[2] = alpha * (K.data[2*3+0]*y0 + K.data[2*3+1]*y1 + K.data[2*3+2]*y2);
        dq[3] = alpha * (K.data[3*3+0]*y0 + K.data[3*3+1]*y1 + K.data[3*3+2]*y2);

        q0 += dq[0];  q1 += dq[1];  q2 += dq[2];  q3 += dq[3];

        /* 归一化 */
        float inv = rsqrt(q0*q0 + q1*q1 + q2*q2 + q3*q3);
        q0 *= inv;  q1 *= inv;  q2 *= inv;  q3 *= inv;

        /* P = P − α·K·H·P */
        {
            mat_t HP;  mat_init(&HP, 3, 4, f->tmp3x4);
            mat_t KHP; mat_init(&KHP,4, 4, f->tmp4x4);
            mat_mul(&H, &P, &HP);
            mat_mul(&K, &HP, &KHP);
            for (int i = 0; i < 16; i++) KHP.data[i] *= alpha;
            mat_sub(&P, &KHP, &P);
        }
    }

done:
    f->q[0] = q0;  f->q[1] = q1;  f->q[2] = q2;  f->q[3] = q3;
}
