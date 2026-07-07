#include "ekf.h"
#include "utils/phys_const.h"
#include <math.h>
#include <string.h>

/* ── 快速 1/√x ── */
static inline float rsqrt(float x)
{
    float y = x;
    long i = *(long *)&y;
    i = 0x5f375a86 - (i >> 1);
    y = *(float *)&i;
    y *= 1.5f - 0.5f * x * y * y;
    return y;
}

/* ================================================================
 *  初始化
 * ================================================================ */

void ekf_init(ekf_t *f, float dt,
              float q_noise, float bias_noise, float acc_r,
              float a_noise, float a_beta)
{
    memset(f, 0, sizeof(*f));

    /* 预计算常量 */
    f->dt      = dt;
    f->hdt     = 0.5f * dt;
    f->a_alpha = 1.0f - a_beta * dt;
    if (f->a_alpha < 0.0f) f->a_alpha = 0.0f;

    /* 噪声 */
    f->q_noise    = q_noise;
    f->bias_noise = bias_noise;
    f->acc_r      = acc_r;
    f->a_noise    = a_noise;

    /* 初始状态 */
    f->q[0] = 1.0f;

    /* P 对角线: 小 P_q 信任初始姿态, 大 P_a 愿意吸收外部加速度 */
    f->P[0*EKF_N+0] = 0.1f;  f->P[1*EKF_N+1] = 0.1f;
    f->P[2*EKF_N+2] = 0.1f;  f->P[3*EKF_N+3] = 0.1f;
    f->P[4*EKF_N+4] = 100.0f;
    f->P[5*EKF_N+5] = 100.0f;
    f->P[6*EKF_N+6] = 10000.0f;
    f->P[7*EKF_N+7] = 10000.0f;

    /* Q 对角 */
    f->Q_diag[0] = q_noise;  f->Q_diag[1] = q_noise;
    f->Q_diag[2] = q_noise;  f->Q_diag[3] = q_noise;
    f->Q_diag[4] = bias_noise;
    f->Q_diag[5] = bias_noise;
    f->Q_diag[6] = a_noise;
    f->Q_diag[7] = a_noise;

    /* R 对角 */
    f->R_diag[0] = acc_r;
    f->R_diag[1] = acc_r;
    f->R_diag[2] = acc_r;

    f->ok = 1;
}

/* ================================================================
 *  8 状态 EKF 更新
 * ================================================================ */

void ekf_update(ekf_t *f,
                float gx, float gy, float gz,
                float ax, float ay, float az)
{
    if (!f || !f->ok) return;

    f->startup_cnt++;

    float dt    = f->dt;
    float hdt   = f->hdt;
    float alpha = f->a_alpha;

    float q0 = f->q[0], q1 = f->q[1], q2 = f->q[2], q3 = f->q[3];
    float bx = f->bias[0], by = f->bias[1];
    float ax_e = f->a_ext[0], ay_e = f->a_ext[1];

    /* ── 1. 去零偏 ── */
    float wx = gx - bx;
    float wy = gy - by;
    float wz = gz - f->bias[2];

    /* ── 2. 状态预测 ── */

    /* 2a. 四元数: 1 阶积分 + 归一化 */
    {
        float q0n = q0 + hdt * (-q1*wx - q2*wy - q3*wz);
        float q1n = q1 + hdt * ( q0*wx + q2*wz - q3*wy);
        float q2n = q2 + hdt * ( q0*wy - q1*wz + q3*wx);
        float q3n = q3 + hdt * ( q0*wz + q1*wy - q2*wx);
        float inv = rsqrt(q0n*q0n + q1n*q1n + q2n*q2n + q3n*q3n);
        q0 = q0n * inv;  q1 = q1n * inv;
        q2 = q2n * inv;  q3 = q3n * inv;
    }

    /* 2b. 外部加速度: 一阶 Markov 衰减 */
    ax_e *= alpha;
    ay_e *= alpha;

    /* ── 3. 构造 F (8×8) ── */
    {
        memset(f->F, 0, sizeof(f->F));

        /* 四元数子块 */
        f->F[0*EKF_N+0] = 1.0f;  f->F[0*EKF_N+1] = -hdt*wx; f->F[0*EKF_N+2] = -hdt*wy; f->F[0*EKF_N+3] = -hdt*wz;
        f->F[1*EKF_N+0] =  hdt*wx; f->F[1*EKF_N+1] = 1.0f;  f->F[1*EKF_N+2] =  hdt*wz; f->F[1*EKF_N+3] = -hdt*wy;
        f->F[2*EKF_N+0] =  hdt*wy; f->F[2*EKF_N+1] = -hdt*wz; f->F[2*EKF_N+2] = 1.0f;  f->F[2*EKF_N+3] =  hdt*wx;
        f->F[3*EKF_N+0] =  hdt*wz; f->F[3*EKF_N+1] =  hdt*wy; f->F[3*EKF_N+2] = -hdt*wx; f->F[3*EKF_N+3] = 1.0f;

        /* 偏置→四元数 耦合 */
        f->F[0*EKF_N+4] =  hdt*q1;  f->F[0*EKF_N+5] =  hdt*q2;
        f->F[1*EKF_N+4] = -hdt*q0;  f->F[1*EKF_N+5] =  hdt*q3;
        f->F[2*EKF_N+4] = -hdt*q3;  f->F[2*EKF_N+5] = -hdt*q0;
        f->F[3*EKF_N+4] =  hdt*q2;  f->F[3*EKF_N+5] = -hdt*q1;

        /* 偏置: I */
        f->F[4*EKF_N+4] = 1.0f;
        f->F[5*EKF_N+5] = 1.0f;

        /* 外部加速度: α·I */
        f->F[6*EKF_N+6] = alpha;
        f->F[7*EKF_N+7] = alpha;
    }

    /* ── 4. P = F·P·F' + Q ── */
    {
        mat_t P;  mat_init(&P,  EKF_N, EKF_N, f->P);
        mat_t F;  mat_init(&F,  EKF_N, EKF_N, f->F);
        mat_t T1; mat_init(&T1, EKF_N, EKF_N, f->t88a);
        mat_t FT; mat_init(&FT, EKF_N, EKF_N, f->t88b);

        mat_trans(&F, &FT);
        mat_mul(&F, &P, &T1);
        mat_mul(&T1, &FT, &P);

        for (int i = 0; i < EKF_N; i++) {
            P.data[i * EKF_N + i] += f->Q_diag[i] * dt;
        }
    }

    /* ── 5. 加速度计修正 ── */
    {
        /* 5a. 传感器异常保护 */
        float an = rsqrt(ax*ax + ay*ay + az*az);
        if (an < 0.005f || an > 200.0f) goto skip_acc;
        float gnorm = 1.0f / an;

        /* 5b. 模长信任度: |a| 偏离 g 越远越不信任 */
        float dev = gnorm - GRAVITY_MSS;
        float trust = 1.0f;
        {
            float adev = fabsf(dev);
            if (adev > 0.5f) {
                trust = 0.5f / adev;
                if (trust < 0.02f) trust = 0.02f;
            }
        }
        float r_scale = 1.0f / trust;

        /* 5c. 重力方向 (单位向量) */
        float h0 = 2.0f * (q1*q3 - q0*q2);
        float h1 = 2.0f * (q0*q1 + q2*q3);
        float h2 = q0*q0 - q1*q1 - q2*q2 + q3*q3;

        /* 5d. 量测预测 */
        float g = GRAVITY_MSS;
        float zp0 = g * h0 + ax_e;
        float zp1 = g * h1 + ay_e;
        float zp2 = g * h2;

        /* 5e. 新息 */
        float y0 = ax - zp0;
        float y1 = ay - zp1;
        float y2 = az - zp2;

        /* 5f. 构造 H (3×8) */
        {
            memset(f->H, 0, sizeof(f->H));

            /* ∂h/∂q */
            f->H[0*EKF_N+0] = -2.0f*g*q2;  f->H[0*EKF_N+1] =  2.0f*g*q3;
            f->H[0*EKF_N+2] = -2.0f*g*q0;  f->H[0*EKF_N+3] =  2.0f*g*q1;
            f->H[1*EKF_N+0] =  2.0f*g*q1;  f->H[1*EKF_N+1] =  2.0f*g*q0;
            f->H[1*EKF_N+2] =  2.0f*g*q3;  f->H[1*EKF_N+3] =  2.0f*g*q2;
            f->H[2*EKF_N+0] =  2.0f*g*q0;  f->H[2*EKF_N+1] = -2.0f*g*q1;
            f->H[2*EKF_N+2] = -2.0f*g*q2;  f->H[2*EKF_N+3] =  2.0f*g*q3;

            /* ∂h/∂a_ext */
            f->H[0*EKF_N+6] = 1.0f;
            f->H[1*EKF_N+7] = 1.0f;
        }

        /* 5g. K = P·H'·inv(H·P·H' + R) */
        mat_t P;   mat_init(&P,   EKF_N, EKF_N, f->P);
        mat_t H;   mat_init(&H,   3, EKF_N, f->H);
        mat_t HT;  mat_init(&HT,  EKF_N, 3, f->t83a);
        mat_t PHt; mat_init(&PHt, EKF_N, 3, f->t83b);
        mat_t S;   mat_init(&S,   3, 3, f->t33);

        mat_trans(&H, &HT);
        mat_mul(&P, &HT, &PHt);
        mat_mul(&H, &PHt, &S);

        S.data[0] += f->R_diag[0] * r_scale;
        S.data[4] += f->R_diag[1] * r_scale;
        S.data[8] += f->R_diag[2] * r_scale;

        mat_t Sinv; mat_init(&Sinv, 3, 3, f->S_inv);
        if (mat_inv(&S, &Sinv) == 0) {
            mat_t K; mat_init(&K, EKF_N, 3, f->K);
            mat_mul(&PHt, &Sinv, &K);

            /* 5h. 新息野值保护 */
            float rk = y0*y0 + y1*y1 + y2*y2;
            float scale = 1.0f;
            if (rk > 50.0f) scale = 50.0f / rk;
            if (scale < 0.01f) scale = 0.01f;

            /* 5i. dx = K·y */
            float dx[EKF_N];
            for (int i = 0; i < EKF_N; i++) {
                dx[i] = scale * (K.data[i*3+0]*y0
                               + K.data[i*3+1]*y1
                               + K.data[i*3+2]*y2);
            }

            /* 5j. 四元数增益自适应: |a|≈g 正常修正, 偏离时压到 0.4% */
            {
                float adev = fabsf(dev);
                float q_gain = 1.0f;
                if      (adev > 1.5f) q_gain = 0.004f;
                else if (adev > 0.3f) q_gain = 1.0f - 0.996f * (adev - 0.3f) / 1.2f;

                /* 启动 3s 内保底 30% */
                if (f->startup_cnt < 3000 && q_gain < 0.3f) q_gain = 0.3f;

                for (int i = 0; i < 4; i++) dx[i] *= q_gain;
            }

            q0 += dx[0];  q1 += dx[1];  q2 += dx[2];  q3 += dx[3];
            bx  += dx[4];  by += dx[5];
            ax_e += dx[6];  ay_e += dx[7];

            /* 四元数归一化 */
            {
                float inv = rsqrt(q0*q0 + q1*q1 + q2*q2 + q3*q3);
                q0 *= inv;  q1 *= inv;  q2 *= inv;  q3 *= inv;
            }

            /* 5k. P = P - K·H·P */
            {
                mat_t HP;  mat_init(&HP,  3, EKF_N, f->t38);
                mat_t KHP; mat_init(&KHP, EKF_N, EKF_N, f->t88a);

                mat_mul(&H, &P, &HP);
                mat_mul(&K, &HP, &KHP);
                mat_sub(&P, &KHP, &P);
            }
        }
    }
    skip_acc: ;

    /* ── 6. 限幅 ── */
    {
        /* 偏置变化率 */
        float lim = 0.01f * dt;
        if (bx >  lim) bx =  lim;  if (bx < -lim) bx = -lim;
        if (by >  lim) by =  lim;  if (by < -lim) by = -lim;

        /* 外部加速度幅值: ±2g */
        if (ax_e >  20.0f) ax_e =  20.0f;  if (ax_e < -20.0f) ax_e = -20.0f;
        if (ay_e >  20.0f) ay_e =  20.0f;  if (ay_e < -20.0f) ay_e = -20.0f;

        /* P 下界 */
        for (int i = 4; i < EKF_N; i++) {
            if (f->P[i*EKF_N+i] < 1e-8f) f->P[i*EKF_N+i] = 1e-8f;
        }

        /* P 上界 */
        for (int i = 0; i < 4; i++) {
            if (f->P[i*EKF_N+i] > 0.25f) f->P[i*EKF_N+i] = 0.25f;
        }
        if (f->P[4*EKF_N+4] > 0.01f)    f->P[4*EKF_N+4] = 0.01f;
        if (f->P[5*EKF_N+5] > 0.01f)    f->P[5*EKF_N+5] = 0.01f;
        if (f->P[6*EKF_N+6] > 50000.0f) f->P[6*EKF_N+6] = 50000.0f;
        if (f->P[7*EKF_N+7] > 50000.0f) f->P[7*EKF_N+7] = 50000.0f;
    }

    /* ── 7. 写回 ── */
    f->q[0] = q0;  f->q[1] = q1;  f->q[2] = q2;  f->q[3] = q3;
    f->bias[0] = bx;  f->bias[1] = by;
    f->a_ext[0] = ax_e;  f->a_ext[1] = ay_e;
}
