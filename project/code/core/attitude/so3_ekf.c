#include "so3_ekf.h"
#include "utils/phys_const.h"
#include <math.h>
#include <string.h>

/* ═══════════════════════════════════════════════════════════
 *  SO(3) 数学工具
 * ═══════════════════════════════════════════════════════════ */

/* 向量 → 反对称矩阵 */
static inline void hat(const float v[3], float M[9])
{
    M[0] = 0.0f;    M[1] = -v[2];  M[2] =  v[1];
    M[3] =  v[2];   M[4] = 0.0f;   M[5] = -v[0];
    M[6] = -v[1];   M[7] =  v[0];  M[8] = 0.0f;
}

/* 3×3 矩阵乘: C = A·B */
static void mul33(const float A[9], const float B[9], float C[9])
{
    for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
            float s = 0.0f;
            for (int k = 0; k < 3; k++) s += A[i*3+k] * B[k*3+j];
            C[i*3+j] = s;
        }
    }
}

/* SO(3) 指数映射: exp(φ̂)  (Rodrigues 公式) */
static void so3_exp(const float phi[3], float R[9])
{
    float a2 = phi[0]*phi[0] + phi[1]*phi[1] + phi[2]*phi[2];
    float a  = sqrtf(a2);

    if (a < 1e-6f) {
        /* 小角近似: exp(φ̂) ≈ I + φ̂ */
        R[0] = 1.0f;    R[1] = -phi[2]; R[2] =  phi[1];
        R[3] =  phi[2]; R[4] = 1.0f;    R[5] = -phi[0];
        R[6] = -phi[1]; R[7] =  phi[0]; R[8] = 1.0f;
        return;
    }

    float sina = sinf(a);
    float cosa = cosf(a);
    float s = sina / a;
    float c = (1.0f - cosa) / a2;

    float W[9];
    hat(phi, W);

    /* W² */
    float W2[9];
    mul33(W, W, W2);

    /* R = I + s·W + c·W² */
    for (int i = 0; i < 9; i++)
        R[i] = ((i == 0 || i == 4 || i == 8) ? 1.0f : 0.0f) + s*W[i] + c*W2[i];
}

/* 5×5 矩阵乘 */
static void mat_mul_5x5(const float A[25], const float B[25], float C[25])
{
    memset(C, 0, 25 * sizeof(float));
    for (int i = 0; i < 5; i++)
        for (int k = 0; k < 5; k++)
            for (int j = 0; j < 5; j++)
                C[i*5+j] += A[i*5+k] * B[k*5+j];
}

static void mat_trans_5x5(const float A[25], float AT[25])
{
    for (int i = 0; i < 5; i++)
        for (int j = 0; j < 5; j++)
            AT[j*5+i] = A[i*5+j];
}

/* 5×5 · 5×3 */
static void mat_mul_5x5_5x3(const float A[25], const float B[15], float C[15])
{
    memset(C, 0, 15 * sizeof(float));
    for (int i = 0; i < 5; i++)
        for (int k = 0; k < 5; k++)
            for (int j = 0; j < 3; j++)
                C[i*3+j] += A[i*5+k] * B[k*3+j];
}

/* 3×5 · 5×5 */
static void mat_mul_3x5_5x5(const float A[15], const float B[25], float C[15])
{
    memset(C, 0, 15 * sizeof(float));
    for (int i = 0; i < 3; i++)
        for (int k = 0; k < 5; k++)
            for (int j = 0; j < 5; j++)
                C[i*5+j] += A[i*5+k] * B[k*5+j];
}

/* 3×5 · 5×3 */
static void mat_mul_3x5_5x3(const float A[15], const float B[15], float C[9])
{
    memset(C, 0, 9 * sizeof(float));
    for (int i = 0; i < 3; i++)
        for (int k = 0; k < 5; k++)
            for (int j = 0; j < 3; j++)
                C[i*3+j] += A[i*5+k] * B[k*3+j];
}

/* 3×3 求逆 (解析) */
static int mat_inv_3x3(const float A[9], float inv[9])
{
    float det = A[0]*(A[4]*A[8] - A[5]*A[7])
              - A[1]*(A[3]*A[8] - A[5]*A[6])
              + A[2]*(A[3]*A[7] - A[4]*A[6]);

    if (fabsf(det) < 1e-15f) return -1;

    float idet = 1.0f / det;
    inv[0] =  (A[4]*A[8] - A[5]*A[7]) * idet;
    inv[1] = -(A[1]*A[8] - A[2]*A[7]) * idet;
    inv[2] =  (A[1]*A[5] - A[2]*A[4]) * idet;
    inv[3] = -(A[3]*A[8] - A[5]*A[6]) * idet;
    inv[4] =  (A[0]*A[8] - A[2]*A[6]) * idet;
    inv[5] = -(A[0]*A[5] - A[2]*A[3]) * idet;
    inv[6] =  (A[3]*A[7] - A[4]*A[6]) * idet;
    inv[7] = -(A[0]*A[7] - A[1]*A[6]) * idet;
    inv[8] =  (A[0]*A[4] - A[1]*A[3]) * idet;
    return 0;
}

static void mat_sub_5x5(const float A[25], const float B[25], float C[25])
{
    for (int i = 0; i < 25; i++) C[i] = A[i] - B[i];
}

/* ═══════════════════════════════════════════════════════════
 *  初始化
 * ═══════════════════════════════════════════════════════════ */

void so3_ekf_init(so3_ekf_t *f, float dt,
                  float q_noise, float bias_noise, float acc_r)
{
    memset(f, 0, sizeof(*f));
    f->dt         = dt;
    f->q_noise    = q_noise;
    f->bias_noise = bias_noise;
    f->acc_r      = acc_r;

    /* 初始姿态: 单位阵 (水平, 机头朝北) */
    f->R[0] = 1.0f;  f->R[4] = 1.0f;  f->R[8] = 1.0f;

    /* P: δθ 大方差, 偏置中等 */
    for (int i = 0; i < 3; i++) f->P[i*SO3_N+i] = 100.0f;
    f->P[3*SO3_N+3] = 100.0f;
    f->P[4*SO3_N+4] = 100.0f;

    /* Q: 过程噪声 */
    for (int i = 0; i < 3; i++) f->Q_diag[i] = q_noise;
    f->Q_diag[3] = bias_noise;
    f->Q_diag[4] = bias_noise;

    /* R: 量测噪声 */
    f->R_diag[0] = acc_r;
    f->R_diag[1] = acc_r;
    f->R_diag[2] = acc_r;

    f->ok = 1;
}

/* ═══════════════════════════════════════════════════════════
 *  UMV-SO(3) 更新
 *
 *  三步:
 *    1. Predict: R̂ = R ⊗ exp((ω-b)·dt)
 *    2. Estimate a_ext: â = M · (y - h(R̂)), D = [e₁ e₂]
 *    3. Correct: R = R̂ ⊗ exp(K · y_clean)
 * ═══════════════════════════════════════════════════════════ */

void so3_ekf_update(so3_ekf_t *f,
                    float gx, float gy, float gz,
                    float ax, float ay, float az)
{
    if (!f || !f->ok) return;

    f->startup_cnt++;

    float dt = f->dt;
    float bx = f->bias[0], by = f->bias[1];

    /* ── 1. 去零偏 ── */
    float wx = gx - bx;
    float wy = gy - by;
    float wz = gz - f->bias[2];

    /* ── 2. Predict: R̂ = R ⊗ exp(ω·dt) ── */
    float phi[3] = { wx * dt, wy * dt, wz * dt };
    float dR[9];
    so3_exp(phi, dR);

    float R_pred[9];
    mul33(f->R, dR, R_pred);

    /* ── 3. 加速度计修正 ── */
    {
        /* 3a. 异常保护 */
        float an = 1.0f / sqrtf(ax*ax + ay*ay + az*az + 1e-20f);
        if (an < 0.005f || an > 200.0f) goto skip_acc;
        float gnorm = 1.0f / an;

        /* 3b. 模长信任度 */
        float dev = gnorm - GRAVITY_MSS;
        float adev = fabsf(dev);
        float trust = 1.0f;
        if (adev > 0.5f) {
            trust = 0.5f / adev;
            if (trust < 0.01f) trust = 0.01f;
        }
        float r_scale = 1.0f / trust;

        /* 3c. 预测加速度计读数: h = R^T · [0,0,g] (反作用力朝上) */
        float g = GRAVITY_MSS;
        float h[3];
        h[0] = R_pred[6] * g;  /* R^T[0,:] · [0,0,g] */
        h[1] = R_pred[7] * g;
        h[2] = R_pred[8] * g;

        /* 3d. 新息 */
        float y[3];
        y[0] = ax - h[0];
        y[1] = ay - h[1];
        y[2] = az - h[2];

        /* 3e. 构造 H (3×5): ∂h/∂δθ = [h×], ∂h/∂b = 0 */
        float H[15];  /* 3×5, row-major */
        memset(H, 0, sizeof(H));
        /* ∂h/∂δθ = [h×] = [[0, -h2, h1], [h2, 0, -h0], [-h1, h0, 0]] */
        H[0*5+0] = 0.0f;    H[0*5+1] = -h[2];  H[0*5+2] =  h[1];
        H[1*5+0] =  h[2];   H[1*5+1] = 0.0f;   H[1*5+2] = -h[0];
        H[2*5+0] = -h[1];   H[2*5+1] =  h[0];  H[2*5+2] = 0.0f;

        /* 3f. 构造 F (5×5): 误差状态转移 */
        /*     F = [I - ω̂·dt,  -I·dt;  0,  I] */
        float F[25];
        memset(F, 0, sizeof(F));
        float W[9];
        float wv[3] = { wx, wy, wz };
        hat(wv, W);

        /* 左上 3×3: I - W·dt */
        for (int i = 0; i < 9; i++) {
            F[(i/3)*5 + (i%3)] = -W[i] * dt;
        }
        F[0*5+0] += 1.0f;  F[1*5+1] += 1.0f;  F[2*5+2] += 1.0f;

        /* 右上 3×2: -I·dt */
        F[0*5+3] = -dt;  F[1*5+4] = -dt;

        /* 左下: 0 */
        /* 右下 2×2: I */
        F[3*5+3] = 1.0f;
        F[4*5+4] = 1.0f;

        /* 3g. P = F·P·F' + Q */
        {
            float T1[25], FT[25];
            mat_trans_5x5(F, FT);
            mat_mul_5x5(F, f->P, T1);
            mat_mul_5x5(T1, FT, f->P);

            for (int i = 0; i < SO3_N; i++)
                f->P[i*SO3_N+i] += f->Q_diag[i] * dt;
        }

        /* 3h. S = H·P·H' + R */
        float PHt[15];  /* 5×3 */
        float S[9];     /* 3×3 */
        {
            float HT[15];  /* 5×3 = transpose of 3×5 */
            for (int i = 0; i < 3; i++)
                for (int j = 0; j < 5; j++)
                    HT[j*3+i] = H[i*5+j];

            mat_mul_5x5_5x3(f->P, HT, PHt);   /* PHt = P·H' (5×3) */
            mat_mul_3x5_5x3(H, PHt, S);        /* S = H·PHt (3×3) */

            S[0] += f->R_diag[0] * r_scale;
            S[4] += f->R_diag[1] * r_scale;
            S[8] += f->R_diag[2] * r_scale;
        }

        /* 3i. UMV 未知输入估计: â = M·y */
        /*     D = [[1,0],[0,1],[0,0]]^T → 仅 X/Y 受污染 */
        /*     D^T·S⁻¹·D (2×2) */
        float Sinv[9];
        if (mat_inv_3x3(S, Sinv) != 0) goto skip_acc;

        /* M = inv(D'·inv(S)·D) · D'·inv(S)  (2×3) */
        /* D^T·Sinv·D */
        float DtSD[4];  /* 2×2 */
        DtSD[0] = Sinv[0];           /* D^T row 0: [1,0,0] */
        DtSD[1] = Sinv[1];
        DtSD[2] = Sinv[3];
        DtSD[3] = Sinv[4];

        /* inv(D^T·Sinv·D) (2×2 解析) */
        float det2 = DtSD[0]*DtSD[3] - DtSD[1]*DtSD[2];
        if (fabsf(det2) < 1e-10f) goto skip_acc;
        float iD[4];
        iD[0] =  DtSD[3] / det2;
        iD[1] = -DtSD[1] / det2;
        iD[2] = -DtSD[2] / det2;
        iD[3] =  DtSD[0] / det2;

        /* M = iD · D^T · Sinv  (2×3) */
        float M[6];  /* 2×3 */
        /* D^T·Sinv = [Sinv row 0; Sinv row 1] */
        M[0] = iD[0]*Sinv[0] + iD[1]*Sinv[3];  /* row 0, col 0 */
        M[1] = iD[0]*Sinv[1] + iD[1]*Sinv[4];  /* row 0, col 1 */
        M[2] = iD[0]*Sinv[2] + iD[1]*Sinv[5];  /* row 0, col 2 */
        M[3] = iD[2]*Sinv[0] + iD[3]*Sinv[3];  /* row 1, col 0 */
        M[4] = iD[2]*Sinv[1] + iD[3]*Sinv[4];  /* row 1, col 1 */
        M[5] = iD[2]*Sinv[2] + iD[3]*Sinv[5];  /* row 1, col 2 */

        /* â = M·y */
        float a_ext_est[2];
        a_ext_est[0] = M[0]*y[0] + M[1]*y[1] + M[2]*y[2];
        a_ext_est[1] = M[3]*y[0] + M[4]*y[1] + M[5]*y[2];
        f->a_ext[0] = a_ext_est[0];
        f->a_ext[1] = a_ext_est[1];

        /* 3j. y_clean = y - D·â  (移除未知输入后参与状态修正) */
        float y_clean[3];
        y_clean[0] = y[0] - a_ext_est[0];  /* D·â = [ax_ext, ay_ext, 0] */
        y_clean[1] = y[1] - a_ext_est[1];
        y_clean[2] = y[2];                  /* Z 分量不受污染 */

        /* 3k. K = PHt·inv(S) (5×3) — PHt 已在 3h 步算好 */
        {
            for (int i = 0; i < 5; i++) {
                f->K[i*3+0] = PHt[i*3+0]*Sinv[0] + PHt[i*3+1]*Sinv[3] + PHt[i*3+2]*Sinv[6];
                f->K[i*3+1] = PHt[i*3+0]*Sinv[1] + PHt[i*3+1]*Sinv[4] + PHt[i*3+2]*Sinv[7];
                f->K[i*3+2] = PHt[i*3+0]*Sinv[2] + PHt[i*3+1]*Sinv[5] + PHt[i*3+2]*Sinv[8];
            }
        }

        /* 3l. 状态修正 */
        /*     dθ = K[0:3,:] · y_clean */
        float dtheta[3];
        dtheta[0] = f->K[0*3+0]*y_clean[0] + f->K[0*3+1]*y_clean[1] + f->K[0*3+2]*y_clean[2];
        dtheta[1] = f->K[1*3+0]*y_clean[0] + f->K[1*3+1]*y_clean[1] + f->K[1*3+2]*y_clean[2];
        dtheta[2] = f->K[2*3+0]*y_clean[0] + f->K[2*3+1]*y_clean[1] + f->K[2*3+2]*y_clean[2];

        /* 偏置修正 */
        bx += f->K[3*3+0]*y_clean[0] + f->K[3*3+1]*y_clean[1] + f->K[3*3+2]*y_clean[2];
        by += f->K[4*3+0]*y_clean[0] + f->K[4*3+1]*y_clean[1] + f->K[4*3+2]*y_clean[2];

        /* R = R_pred ⊗ exp(dθ)  (乘法校正) */
        float dR_corr[9];
        so3_exp(dtheta, dR_corr);
        mul33(R_pred, dR_corr, f->R);

        /* 3m. P = P - K·H·P */
        {
            float HP[15];   /* 3×5 */
            mat_mul_3x5_5x5(H, f->P, HP);

            float KHP[25];  /* 5×5 */
            /* KHP = K(5×3) * HP(3×5) */
            memset(KHP, 0, sizeof(KHP));
            for (int i = 0; i < 5; i++)
                for (int k = 0; k < 3; k++)
                    for (int j = 0; j < 5; j++)
                        KHP[i*5+j] += f->K[i*3+k] * HP[k*5+j];

            mat_sub_5x5(f->P, KHP, f->P);
        }
    }
    skip_acc: ;

    /* ── 4. 限幅 ── */
    {
        float lim = 0.01f * dt;
        if (bx >  lim) bx =  lim;  if (bx < -lim) bx = -lim;
        if (by >  lim) by =  lim;  if (by < -lim) by = -lim;

        for (int i = 0; i < SO3_N; i++) {
            if (f->P[i*SO3_N+i] < 1e-8f)  f->P[i*SO3_N+i] = 1e-8f;
        }
        for (int i = 0; i < 3; i++) {
            if (f->P[i*SO3_N+i] > 0.25f)   f->P[i*SO3_N+i] = 0.25f;
        }
        if (f->P[3*SO3_N+3] > 0.01f)  f->P[3*SO3_N+3] = 0.01f;
        if (f->P[4*SO3_N+4] > 0.01f)  f->P[4*SO3_N+4] = 0.01f;
    }

    /* ── 5. 写回 ── */
    f->bias[0] = bx;  f->bias[1] = by;
}
