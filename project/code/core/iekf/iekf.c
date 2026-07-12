#include "iekf.h"
#include "config.h"
#include "utils/phys_const.h"
#include <math.h>
#include <string.h>

/* ═══════════════════════════════════════════════════════════════
 *  SO(3) 数学工具
 * ═══════════════════════════════════════════════════════════════ */

/* v ∈ ℝ³ → v^ ∈ so(3)  (3×3 反对称, 行主序) */
static void hat(const float v[3], float M[9])
{
    M[0] = 0.0f;    M[1] = -v[2];  M[2] =  v[1];
    M[3] =  v[2];   M[4] = 0.0f;   M[5] = -v[0];
    M[6] = -v[1];   M[7] =  v[0];  M[8] = 0.0f;
}

/* 3×3 矩阵乘: C = A·B  (行主序) */
static void mat33_mul(const float A[9], const float B[9], float C[9])
{
    for (int i = 0; i < 3; i++) {
        float *cr = &C[i*3];
        for (int j = 0; j < 3; j++) {
            cr[j] = A[i*3+0]*B[0*3+j] + A[i*3+1]*B[1*3+j] + A[i*3+2]*B[2*3+j];
        }
    }
}

/* SO(3) 指数映射: exp(φ^)  (Rodrigues), 行主序输出 */
static void so3_exp(const float phi[3], float R[9])
{
    float a2 = phi[0]*phi[0] + phi[1]*phi[1] + phi[2]*phi[2];
    float a  = sqrtf(a2);

    /* R = I (row-major) */
    R[0] = 1.0f; R[1] = 0.0f; R[2] = 0.0f;
    R[3] = 0.0f; R[4] = 1.0f; R[5] = 0.0f;
    R[6] = 0.0f; R[7] = 0.0f; R[8] = 1.0f;

    if (a < 1e-6f) {
        /* 小角: R ≈ I + φ^  (行主序) */
        R[1] = -phi[2]; R[2] =  phi[1];
        R[3] =  phi[2]; R[5] = -phi[0];
        R[6] = -phi[1]; R[7] =  phi[0];
        return;
    }

    float sina = sinf(a);
    float cosa = cosf(a);
    float s = sina / a;
    float c = (1.0f - cosa) / a2;

    float W[9];
    hat(phi, W);

    /* R = I + s·W + c·W²  (行主序) */
    float W2[9];
    mat33_mul(W, W, W2);

    for (int i = 0; i < 9; i++)
        R[i] += s*W[i] + c*W2[i];
}

/* Rᵀ (转置 = 逆 for SO(3))  (行主序) */
static void mat33_transpose(const float A[9], float AT[9])
{
    AT[0] = A[0]; AT[1] = A[3]; AT[2] = A[6];
    AT[3] = A[1]; AT[4] = A[4]; AT[5] = A[7];
    AT[6] = A[2]; AT[7] = A[5]; AT[8] = A[8];
}

/* R(行主序) → 四元数 (w,x,y,z) */
void iekf_rot_to_quat(const float R[9], float q[4])
{
    float t = R[0] + R[4] + R[8];  /* trace */

    if (t > 0.0f) {
        float s = sqrtf(t + 1.0f) * 2.0f;
        q[0] = 0.25f * s;
        q[1] = (R[7] - R[5]) / s;
        q[2] = (R[2] - R[6]) / s;
        q[3] = (R[3] - R[1]) / s;
    } else if (R[0] > R[4] && R[0] > R[8]) {
        float s = sqrtf(1.0f + R[0] - R[4] - R[8]) * 2.0f;
        q[0] = (R[7] - R[5]) / s;
        q[1] = 0.25f * s;
        q[2] = (R[1] + R[3]) / s;
        q[3] = (R[2] + R[6]) / s;
    } else if (R[4] > R[8]) {
        float s = sqrtf(1.0f + R[4] - R[0] - R[8]) * 2.0f;
        q[0] = (R[2] - R[6]) / s;
        q[1] = (R[1] + R[3]) / s;
        q[2] = 0.25f * s;
        q[3] = (R[5] + R[7]) / s;
    } else {
        float s = sqrtf(1.0f + R[8] - R[0] - R[4]) * 2.0f;
        q[0] = (R[3] - R[1]) / s;
        q[1] = (R[2] + R[6]) / s;
        q[2] = (R[5] + R[7]) / s;
        q[3] = 0.25f * s;
    }
}


/* ═══════════════════════════════════════════════════════════════
 *  通用矩阵运算 (参数化状态维度 N = IEKF_N)
 *
 *  与 v1 的区别: 所有函数泛化为接受 N (状态维) 和 M (观测维)
 *  参数, 不再写死 9×9。这使将来扩展状态维度 (如偏置) 无需重写
 *  矩阵运算。
 * ═══════════════════════════════════════════════════════════════ */

/* B(M×N) = A(N×M)ᵀ */
static void mat_transpose(int rows, int cols, const float *A, float *B)
{
    for (int i = 0; i < rows; i++)
        for (int j = 0; j < cols; j++)
            B[j*rows + i] = A[i*cols + j];
}

/* C(N×N) = A(N×N) · B(N×N) */
static void mat_mul_NN(int N, const float *A, const float *B, float *C)
{
    memset(C, 0, (size_t)(N*N) * sizeof(float));
    for (int i = 0; i < N; i++)
        for (int k = 0; k < N; k++)
            for (int j = 0; j < N; j++)
                C[i*N+j] += A[i*N+k] * B[k*N+j];
}

/* C(N×M) = A(N×N) · B(N×M) */
static void mat_mul_NN_NM(int N, int M, const float *A, const float *B, float *C)
{
    memset(C, 0, (size_t)(N*M) * sizeof(float));
    for (int i = 0; i < N; i++)
        for (int k = 0; k < N; k++)
            for (int j = 0; j < M; j++)
                C[i*M+j] += A[i*N+k] * B[k*M+j];
}

/* C(M×N) = A(M×N) · B(N×N) */
static void mat_mul_MN_NN(int M, int N, const float *A, const float *B, float *C)
{
    memset(C, 0, (size_t)(M*N) * sizeof(float));
    for (int i = 0; i < M; i++)
        for (int k = 0; k < N; k++)
            for (int j = 0; j < N; j++)
                C[i*N+j] += A[i*N+k] * B[k*N+j];
}

/* D(M×M) = A(M×N) · B(N×M)
 * 用于 H · (Σ·Hᵀ): A=H(M×N), B=Σ·Hᵀ(N×M)
 * B 按 N×M 行主序存储: B[row*M+col].
 * D(i,j) = Σ_k A(i,k)·B(k,j)
 */
static void mat_mul_MN_NM(int M, int N, const float *A, const float *B, float *D)
{
    memset(D, 0, (size_t)(M*M) * sizeof(float));
    for (int i = 0; i < M; i++)
        for (int k = 0; k < N; k++)
            for (int j = 0; j < M; j++)
                D[i*M+j] += A[i*N+k] * B[k*M+j];
}

/* y(N) = A(N×M) · x(M) */
static void mat_mul_NM_M1(int N, int M, const float *A, const float *x, float *y)
{
    memset(y, 0, (size_t)N * sizeof(float));
    for (int i = 0; i < N; i++)
        for (int j = 0; j < M; j++)
            y[i] += A[i*M+j] * x[j];
}

/* C(N×N) = I_N − A(N×M) · B(M×N)   (用于 I−K·H) */
static void mat_I_sub_AB(int N, int M, const float *A, const float *B, float *C)
{
    /* C = I */
    memset(C, 0, (size_t)(N*N) * sizeof(float));
    for (int i = 0; i < N; i++) C[i*N+i] = 1.0f;

    /* C -= A·B */
    for (int i = 0; i < N; i++)
        for (int k = 0; k < M; k++)
            for (int j = 0; j < N; j++)
                C[i*N+j] -= A[i*M+k] * B[k*N+j];
}


/* ═══════════════════════════════════════════════════════════════
 *  Cholesky 分解 + 前代/回代 (N×N, 正定对称)
 *  用于 S = L·Lᵀ → S⁻¹
 * ═══════════════════════════════════════════════════════════════ */

static int cholesky(int N, const float *A, float *L)
{
    memset(L, 0, (size_t)(N*N) * sizeof(float));

    for (int i = 0; i < N; i++) {
        for (int j = 0; j <= i; j++) {
            float s = 0.0f;
            for (int k = 0; k < j; k++)
                s += L[i*N+k] * L[j*N+k];

            if (i == j) {
                float d = A[i*N+i] - s;
                if (d <= 0.0f) return -1;   /* 不正定 */
                L[i*N+i] = sqrtf(d);
            } else {
                float denom = L[j*N+j];
                if (denom < 1e-15f) return -1;
                L[i*N+j] = (A[i*N+j] - s) / denom;
            }
        }
    }
    return 0;
}

/* 前代: L·y = b → y */
static void cholesky_forward(int N, const float *L, const float *b, float *y)
{
    for (int i = 0; i < N; i++) {
        float s = b[i];
        for (int j = 0; j < i; j++)
            s -= L[i*N+j] * y[j];
        y[i] = s / L[i*N+i];
    }
}

/* 回代: Lᵀ·x = y → x */
static void cholesky_backward(int N, const float *L, const float *y, float *x)
{
    for (int i = N - 1; i >= 0; i--) {
        float s = y[i];
        for (int j = i + 1; j < N; j++)
            s -= L[j*N+i] * x[j];
        x[i] = s / L[i*N+i];
    }
}

/* S⁻¹ (全逆, 用于较小 N):  解 S·S⁻¹ = I */
static int mat_inv_cholesky(int N, const float *S, float *Sinv)
{
    float L[IEKF_OBS_MAX * IEKF_OBS_MAX];
    if (cholesky(N, S, L) != 0) return -1;

    for (int j = 0; j < N; j++) {
        float e[IEKF_OBS_MAX] = {0};
        e[j] = 1.0f;

        float y[IEKF_OBS_MAX], x[IEKF_OBS_MAX];
        cholesky_forward(N, L, e, y);
        cholesky_backward(N, L, y, x);

        for (int i = 0; i < N; i++)
            Sinv[i*N+j] = x[i];
    }
    return 0;
}


/* ═══════════════════════════════════════════════════════════════
 *  TOF 区方向预计算
 * ═══════════════════════════════════════════════════════════════ */

static float s_tof_r_body[TOF_N_ZONES][3];
static uint8 s_tof_r_ready;

static void tof_precompute_directions(void)
{
    if (s_tof_r_ready) return;

    /* ════════════════════════════════════════════════════════════
     *  VL53L8CX 4×4, FoV ≈ 43°×43°
     *
     *  传感器右手系 (ST 约定):
     *    +Z = 光轴, 指向场景 (出射到地面)
     *    +X, +Y = SPAD 阵列行/列方向
     *
     *  zone k = i*4 + j, i=row(0..3), j=col(0..3)
     *    row 0 ≈ sensor +Y 方向
     *    col 0 ≈ sensor +X 方向
     *
     *  每区离轴角 (传感器系):
     *    θx = (j−1.5)·FoV/4  水平 (col 方向)
     *    θy = (i−1.5)·FoV/4  垂直 (row 方向)
     *    r_sensor = normalize(tan(θx), tan(θy), 1)
     *
     *  安装变换 R_s2b (2 参数):
     *    R_s2b = Rz(yaw) · diag(1, mirror?−1:1, −1)
     *    旋转 TOF_MOUNT_YAW_DEG° + 可选镜像 TOF_MOUNT_MIRROR
     *    body FLU: +X=前, +Y=左
     * ════════════════════════════════════════════════════════════ */

    const float step  = TOF_FOV_DEG / 4.0f * (PI_F / 180.0f);
    const float yaw   = TOF_MOUNT_YAW_DEG * (PI_F / 180.0f);
    const float cy    = cosf(yaw);
    const float sy    = sinf(yaw);

    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            int   k  = i * 4 + j;
            float tx = ((float)j - 1.5f) * step;
            float ty = ((float)i - 1.5f) * step;

            float sx = tanf(tx);
            float sy_ = tanf(ty);
            float sn = sqrtf(sx*sx + sy_*sy_ + 1.0f);

            const float fy  = TOF_MOUNT_MIRROR ? -1.0f : 1.0f;
            float bx = sx / sn;
            float by = fy * sy_ / sn;
            s_tof_r_body[k][0] = cy * bx - sy * by;
            s_tof_r_body[k][1] = sy * bx + cy * by;
            s_tof_r_body[k][2] = -1.0f / sn;
        }
    }
    s_tof_r_ready = 1;
}


/* ═══════════════════════════════════════════════════════════════
 *  初始化
 * ═══════════════════════════════════════════════════════════════ */

void iekf_init(iekf_t *f, float dt,
               float gyro_noise, float acc_noise,
               float roll0, float pitch0,
               float P0_z)
{
    memset(f, 0, sizeof(*f));
    tof_precompute_directions();

    f->s.dt         = dt;
    f->s.gyro_noise = gyro_noise;
    f->s.acc_noise  = acc_noise;

    /* 初始姿态: 从静止加速度粗对准的 roll/pitch, yaw=0 (待视觉修正) */
    float cr = cosf(roll0),  sr = sinf(roll0);
    float cp = cosf(pitch0), sp = sinf(pitch0);

    /* R_body→world = Rz(0)·Ry(pitch)·Rx(roll)  (行主序) */
    f->x.R[0] = cp;            f->x.R[3] = sp*sr;         f->x.R[6] = sp*cr;
    f->x.R[1] = 0.0f;          f->x.R[4] = cr;            f->x.R[7] = -sr;
    f->x.R[2] = -sp;           f->x.R[5] = cp*sr;         f->x.R[8] = cp*cr;

    /* 初始位置/速度 */
    f->x.v[0] = 0.0f;  f->x.v[1] = 0.0f;  f->x.v[2] = 0.0f;
    f->x.P[0] = 0.0f;  f->x.P[1] = 0.0f;  f->x.P[2] = P0_z;

    /* 初始协方差 (diag) */
    float *S = f->s.Sigma;
    S[0*IEKF_N+0] = S[1*IEKF_N+1] = S[2*IEKF_N+2] = IEKF_P0_ATT;
    S[3*IEKF_N+3] = S[4*IEKF_N+4] = S[5*IEKF_N+5] = IEKF_P0_VEL;
    S[6*IEKF_N+6] = S[7*IEKF_N+7] = IEKF_P0_POS_XY;
    S[8*IEKF_N+8] = IEKF_P0_POS_Z;

    f->s.initialized = 1;
}


/* ═══════════════════════════════════════════════════════════════
 *  预测步 (1kHz)
 *
 *  名义:
 *    R̂ ← R̂ · exp(ω·dt)
 *    v̂ ← v̂ + (R̂·a_b + g_w)·dt
 *    P̂ ← P̂ + v̂·dt + ½(R̂·a_b + g_w)·dt²
 *
 *  误差 F (9×9):
 *          [ −ω^       0    0  ]
 *    A =   [ (R·a)^    0    0  ]
 *          [   0       I    0  ]
 *    F = I + A·dt
 * ═══════════════════════════════════════════════════════════════ */

void ie_kf_predict(iekf_t *f,
                   float gx, float gy, float gz,
                   float ax, float ay, float az)
{
    if (!f->s.initialized) return;
    f->s.frame++;

    float dt = f->s.dt;

    /* ── 1. 姿态预测: R̂_pred = R̂ · exp(ω·dt) ── */
    float phi[3] = { gx * dt, gy * dt, gz * dt };
    float dR[9];
    so3_exp(phi, dR);

    float R_pred[9];
    mat33_mul(f->x.R, dR, R_pred);

    /* 加速度计 cm/s² */
    float axc = ax * G_CMSS;
    float ayc = ay * G_CMSS;
    float azc = az * G_CMSS;

    /* ── 2. 世界加速度: a_world = a_b.z · R_pred[:,2] (推力纯 body-Z) ── */
    float a_world[3] = {
        azc * R_pred[6],
        azc * R_pred[7],
        azc * R_pred[8]
    };

    /* 世界总加速度: a_ext = a_world + g_w */
    float a_ext[3] = {
        a_world[0],
        a_world[1],
        a_world[2] - G_CMSS
    };

    /* ── 3. 速度/位置预测 ── */
    float dt2_2 = 0.5f * dt * dt;

    float v_pred[3] = {
        f->x.v[0] + a_ext[0] * dt,
        f->x.v[1] + a_ext[1] * dt,
        f->x.v[2] + a_ext[2] * dt
    };

    float P_pred[3] = {
        f->x.P[0] + f->x.v[0]*dt + a_ext[0]*dt2_2,
        f->x.P[1] + f->x.v[1]*dt + a_ext[1]*dt2_2,
        f->x.P[2] + f->x.v[2]*dt + a_ext[2]*dt2_2
    };

    /* ── 4. 协方差传播: Σ = F·Σ·Fᵀ + Q ── */
    float Wa[9];
    hat(a_world, Wa);

    float F[IEKF_N * IEKF_N];
    memset(F, 0, sizeof(F));

    /* 行 0-2: 姿态误差 F[0:3, 0:3] = I − ω^·dt */
    float Wh[9];
    float wv[3] = {gx, gy, gz};
    hat(wv, Wh);

    F[0*IEKF_N+0] = 1.0f - Wh[0]*dt;  F[0*IEKF_N+1] =      - Wh[1]*dt;  F[0*IEKF_N+2] =      - Wh[2]*dt;
    F[1*IEKF_N+0] =      - Wh[3]*dt;  F[1*IEKF_N+1] = 1.0f - Wh[4]*dt;  F[1*IEKF_N+2] =      - Wh[5]*dt;
    F[2*IEKF_N+0] =      - Wh[6]*dt;  F[2*IEKF_N+1] =      - Wh[7]*dt;  F[2*IEKF_N+2] = 1.0f - Wh[8]*dt;

    /* 行 3-5: 速度误差 F[3:6, 0:3] = Wa·dt, F[3:6, 3:6] = I */
    F[3*IEKF_N+0] = Wa[0]*dt;  F[3*IEKF_N+1] = Wa[1]*dt;  F[3*IEKF_N+2] = Wa[2]*dt;
    F[4*IEKF_N+0] = Wa[3]*dt;  F[4*IEKF_N+1] = Wa[4]*dt;  F[4*IEKF_N+2] = Wa[5]*dt;
    F[5*IEKF_N+0] = Wa[6]*dt;  F[5*IEKF_N+1] = Wa[7]*dt;  F[5*IEKF_N+2] = Wa[8]*dt;
    F[3*IEKF_N+3] = 1.0f;  F[4*IEKF_N+4] = 1.0f;  F[5*IEKF_N+5] = 1.0f;

    /* 行 6-8: 位置误差 F[6:9, 3:6] = I·dt, F[6:9, 6:9] = I */
    F[6*IEKF_N+3] = dt;   F[7*IEKF_N+4] = dt;   F[8*IEKF_N+5] = dt;
    F[6*IEKF_N+6] = 1.0f; F[7*IEKF_N+7] = 1.0f; F[8*IEKF_N+8] = 1.0f;

    /* Σ_pred = F·Σ·Fᵀ */
    float F_Sigma[IEKF_N * IEKF_N], FT[IEKF_N * IEKF_N], Sigma_pred[IEKF_N * IEKF_N];
    mat_mul_NN(IEKF_N, F, f->s.Sigma, F_Sigma);
    mat_transpose(IEKF_N, IEKF_N, F, FT);
    mat_mul_NN(IEKF_N, F_Sigma, FT, Sigma_pred);

    /* + Q (对角近似) */
    float qw = f->s.gyro_noise * dt;
    float qa = f->s.acc_noise  * dt;
    Sigma_pred[0*IEKF_N+0] += qw;  Sigma_pred[1*IEKF_N+1] += qw;  Sigma_pred[2*IEKF_N+2] += qw;
    Sigma_pred[3*IEKF_N+3] += qa;  Sigma_pred[4*IEKF_N+4] += qa;  Sigma_pred[5*IEKF_N+5] += qa;

    /* ── 5. 写回名义状态 ── */
    memcpy(f->x.R, R_pred, sizeof(R_pred));
    memcpy(f->x.v, v_pred, sizeof(v_pred));
    memcpy(f->x.P, P_pred, sizeof(P_pred));
    memcpy(f->s.Sigma, Sigma_pred, sizeof(Sigma_pred));

    /* 调试: 世界Z比力 (g 单位) */
    f->s.f_z_g = R_pred[6] * ax + R_pred[7] * ay + R_pred[8] * az;
}


/* ═══════════════════════════════════════════════════════════════
 *  观测构造器
 * ═══════════════════════════════════════════════════════════════ */

void iekf_obs_init(iekf_obs_t *obs)
{
    memset(obs, 0, sizeof(*obs));
}


/* ── TOF 16区块 ── */
void iekf_tof_block(iekf_obs_t *obs, iekf_t *f,
                    const tof_data_t *tof)
{
    if (!tof || !tof->fresh) return;

    float R20 = f->x.R[6], R21 = f->x.R[7], R22 = f->x.R[8];
    float Pz  = f->x.P[2];
    float S_diag = f->s.Sigma[8*IEKF_N+8];

    float raw_sum  = 0.0f;
    int   raw_cnt  = 0;

    for (int k = 0; k < TOF_N_ZONES && obs->n < IEKF_OBS_MAX; k++) {
        if (tof->status[k] != 5U && tof->status[k] != 9U) continue;
        if (tof->dist_mm[k] <= 0) continue;

        float dist = (float)tof->dist_mm[k] * 0.1f;
        float *r   = s_tof_r_body[k];

        float proj = R20*r[0] + R21*r[1] + R22*r[2];
        if (proj < 0.01f) continue;

        float inv_proj = 1.0f / proj;
        float d_pred   = -Pz * inv_proj;

        /* χ² 检验 */
        float yk = dist - d_pred;
        float Sk = S_diag * inv_proj * inv_proj + IEKF_R_TOF;
        float chi2 = yk * yk / (Sk + IEKF_EPS);
        if (chi2 > IEKF_CHI2_99_1DOF) continue;

        int n = obs->n;
        obs->z[n] = dist;
        obs->h[n] = d_pred;
        obs->R_diag[n] = IEKF_R_TOF;

        float *H = &obs->H[n * IEKF_N];

        float sf = d_pred * inv_proj;
        H[0] = -sf * (0.0f*r[0] - R22*r[1] + R21*r[2]);
        H[1] = -sf * (R22*r[0] + 0.0f*r[1] - R20*r[2]);
        H[2] = -sf * (-R21*r[0] + R20*r[1] + 0.0f*r[2]);
        H[3] = 0.0f;  H[4] = 0.0f;  H[5] = 0.0f;
        H[6] = 0.0f;  H[7] = 0.0f;  H[8] = -inv_proj;

        raw_sum += dist; raw_cnt++;
        obs->n++;
    }

    if (raw_cnt > 0)
        f->s.tof_raw_cm = raw_sum / (float)raw_cnt;
}


/* ── 视觉区块: cam系射线 → body系 ── */
static void cam_ray_to_body(const float R_cb[9], float rx, float ry, float rz,
                             float b[3])
{
    b[0] = R_cb[0]*rx + R_cb[3]*ry + R_cb[6]*rz;
    b[1] = R_cb[1]*rx + R_cb[4]*ry + R_cb[7]*rz;
    b[2] = R_cb[2]*rx + R_cb[5]*ry + R_cb[8]*rz;
}

void iekf_vision_block(iekf_obs_t *obs, const iekf_t *f,
                       const vision_ray_t *vis_a,
                       const vision_ray_t *vis_b,
                       const float R_cam_body_a[9],
                       const float R_cam_body_b[9],
                       const car_state_t *car)
{
    if (!vis_a && !vis_b) return;

    float u_b[3], t_b[3];
    float vc[2], vd[2];
    float conf = 0.0f;
    bool  ok   = false;

    bool ha = vis_a && vis_a->v_found;
    bool hb = vis_b && vis_b->v_found;

    if (ha && hb) {
        float ca = vis_a->v_confidence > 0.1f ? vis_a->v_confidence : 0.1f;
        float cb = vis_b->v_confidence > 0.1f ? vis_b->v_confidence : 0.1f;
        float inv = 1.0f / (ca + cb);
        float wa = ca * inv, wb = cb * inv;
        vc[0] = wa*vis_a->v_center.x + wb*vis_b->v_center.x;
        vc[1] = wa*vis_a->v_center.y + wb*vis_b->v_center.y;
        vd[0] = wa*(vis_a->v_tip.x - vis_a->v_center.x)
              + wb*(vis_b->v_tip.x - vis_b->v_center.x);
        vd[1] = wa*(vis_a->v_tip.y - vis_a->v_center.y)
              + wb*(vis_b->v_tip.y - vis_b->v_center.y);
        conf  = ca + cb > 2.0f ? 1.0f : (ca + cb) * 0.5f;
        ok    = true;
    } else if (ha) {
        vc[0] = vis_a->v_center.x;  vc[1] = vis_a->v_center.y;
        vd[0] = vis_a->v_tip.x - vis_a->v_center.x;
        vd[1] = vis_a->v_tip.y - vis_a->v_center.y;
        conf  = vis_a->v_confidence;
        ok    = true;
    } else if (hb) {
        vc[0] = vis_b->v_center.x;  vc[1] = vis_b->v_center.y;
        vd[0] = vis_b->v_tip.x - vis_b->v_center.x;
        vd[1] = vis_b->v_tip.y - vis_b->v_center.y;
        conf  = vis_b->v_confidence;
        ok    = true;
    }

    if (!ok) return;

    const float *R_cb = ha ? R_cam_body_a : R_cam_body_b;

    /* V 视线 u_b */
    float r2_c = vc[0]*vc[0] + vc[1]*vc[1];
    float rz_c  = (r2_c < 1.0f) ? sqrtf(1.0f - r2_c) : 0.0f;
    if (rz_c < 0.001f) return;

    cam_ray_to_body(R_cb, vc[0], vc[1], rz_c, u_b);

    /* V 切向 t_b */
    float rx_tip = vc[0] + vd[0], ry_tip = vc[1] + vd[1];
    float r2_t   = rx_tip*rx_tip + ry_tip*ry_tip;
    float rz_tip = (r2_t < 1.0f) ? sqrtf(1.0f - r2_t) : 0.0f;

    float center_b[3], tip_b[3];
    cam_ray_to_body(R_cb, vc[0],   vc[1],   rz_c,   center_b);
    cam_ray_to_body(R_cb, rx_tip,  ry_tip,  rz_tip, tip_b);

    float tbx = tip_b[0] - center_b[0];
    float tby = tip_b[1] - center_b[1];
    float tn  = sqrtf(tbx*tbx + tby*tby);
    if (tn < 0.001f) return;

    t_b[0] = tbx / tn;
    t_b[1] = tby / tn;
    t_b[2] = 0.0f;

    /* p_w: V 中心世界坐标 */
    float p_w[3];
    if (car) {
        p_w[0] = car->pos_x;
        p_w[1] = car->pos_y;
        p_w[2] = 0.0f;
    } else {
        return;
    }

    /* t_w: V 方向世界向量 */
    float vy = car->yaw + V_YAW_OFFSET_DEG * (PI_F / 180.0f);
    float t_w[3] = { cosf(vy), sinf(vy), 0.0f };

    /* 观测预测 */
    float RT[9];
    mat33_transpose(f->x.R, RT);

    float dx = p_w[0] - f->x.P[0];
    float dy = p_w[1] - f->x.P[1];
    float dz = p_w[2] - f->x.P[2];
    float D  = sqrtf(dx*dx + dy*dy + dz*dz);
    if (D < 1.0f) D = 1.0f;

    float inv_D = 1.0f / D;
    float u_w[3] = { dx*inv_D, dy*inv_D, dz*inv_D };

    float u_pred[3];
    u_pred[0] = RT[0]*u_w[0] + RT[1]*u_w[1] + RT[2]*u_w[2];
    u_pred[1] = RT[3]*u_w[0] + RT[4]*u_w[1] + RT[5]*u_w[2];
    u_pred[2] = RT[6]*u_w[0] + RT[7]*u_w[1] + RT[8]*u_w[2];

    float t_pred[3];
    t_pred[0] = RT[0]*t_w[0] + RT[1]*t_w[1] + RT[2]*t_w[2];
    t_pred[1] = RT[3]*t_w[0] + RT[4]*t_w[1] + RT[5]*t_w[2];
    t_pred[2] = RT[6]*t_w[0] + RT[7]*t_w[1] + RT[8]*t_w[2];

    /* ── V 视线块 ── */
    if (obs->n + 3 <= IEKF_OBS_MAX) {
        int n = obs->n;
        float u_hat[9];

        for (int i = 0; i < 3; i++) {
            obs->z[n+i] = u_b[i];
            obs->h[n+i] = u_pred[i];
            obs->R_diag[n+i] = IEKF_R_U;
        }

        hat(u_pred, u_hat);

        for (int i = 0; i < 3; i++) {
            float *H = &obs->H[(n+i) * IEKF_N];
            for (int j = 0; j < 3; j++)
                H[j] = -u_hat[i*3+j];
            H[3] = 0.0f; H[4] = 0.0f; H[5] = 0.0f;
            for (int j = 0; j < 3; j++) {
                H[6+j] = -(RT[i*3+j] - RT[i*3+0]*u_w[0]*u_w[j]
                                      - RT[i*3+1]*u_w[1]*u_w[j]
                                      - RT[i*3+2]*u_w[2]*u_w[j]) * inv_D;
            }
        }
        obs->n += 3;
    }

    /* ── V 切向块 ── */
    if (obs->n + 3 <= IEKF_OBS_MAX) {
        int n = obs->n;
        float t_hat_[9];
        hat(t_pred, t_hat_);   /* 计算一次, 三行共用 */

        for (int i = 0; i < 3; i++) {
            obs->z[n+i] = t_b[i];
            obs->h[n+i] = t_pred[i];
            obs->R_diag[n+i] = IEKF_R_T;
        }

        for (int i = 0; i < 3; i++) {
            float *H = &obs->H[(n+i) * IEKF_N];
            for (int j = 0; j < 3; j++)
                H[j] = -t_hat_[i*3+j];
            H[3] = 0.0f; H[4] = 0.0f; H[5] = 0.0f;
            H[6] = 0.0f; H[7] = 0.0f; H[8] = 0.0f;
        }
        obs->n += 3;
    }
}


/* ── 侧向比力约束块 ── */
void iekf_lateral_block(iekf_obs_t *obs, const iekf_t *f,
                        float ax, float ay, float az,
                        float gyro_norm)
{
    (void)az;

    float a_lat = sqrtf(ax*ax + ay*ay);

    if (gyro_norm > LATERAL_GYRO_THRESH || a_lat > LATERAL_ACC_THRESH * 3.0f)
        return;

    float w;
    if (a_lat < LATERAL_ACC_THRESH)
        w = 1.0f;
    else if (a_lat > LATERAL_ACC_THRESH * 2.0f)
        w = 0.0f;
    else
        w = (LATERAL_ACC_THRESH * 2.0f - a_lat) / LATERAL_ACC_THRESH;

    float r_val = w*IEKF_R_LAT_S + (1.0f-w)*IEKF_R_LAT_L;
    if (r_val > 1e5f) return;

    float RT[9];
    mat33_transpose(f->x.R, RT);

    float gw_b[3] = {
        -G_CMSS * f->x.R[6],
        -G_CMSS * f->x.R[7],
        -G_CMSS * f->x.R[8]
    };

    float ax_cm = ax * G_CMSS;
    float ay_cm = ay * G_CMSS;

    float hx = ax_cm - gw_b[0];
    float hy = ay_cm - gw_b[1];

    if (obs->n + 2 > IEKF_OBS_MAX) return;
    int n = obs->n;

    obs->z[n+0] = 0.0f;
    obs->z[n+1] = 0.0f;
    obs->h[n+0] = hx;
    obs->h[n+1] = hy;
    obs->R_diag[n+0] = r_val;
    obs->R_diag[n+1] = r_val;

    float gw_hat[9];
    hat(gw_b, gw_hat);

    float *H0 = &obs->H[n * IEKF_N];
    H0[0] = -gw_hat[0];  H0[1] = -gw_hat[1];  H0[2] = -gw_hat[2];
    H0[3] = 0.0f;  H0[4] = 0.0f;  H0[5] = 0.0f;
    H0[6] = 0.0f;  H0[7] = 0.0f;  H0[8] = 0.0f;

    float *H1 = &obs->H[(n+1) * IEKF_N];
    H1[0] = -gw_hat[3];  H1[1] = -gw_hat[4];  H1[2] = -gw_hat[5];
    H1[3] = 0.0f;  H1[4] = 0.0f;  H1[5] = 0.0f;
    H1[6] = 0.0f;  H1[7] = 0.0f;  H1[8] = 0.0f;

    obs->n += 2;
}


/* ═══════════════════════════════════════════════════════════════
 *  IEKF 更新步
 *
 *  δx = K · ỹ
 *  R̂ ← R̂ · exp(δξ),  v̂ += δv,  P̂ += δP
 *
 *  Joseph 形式协方差 + 对称化 + 限幅
 * ═══════════════════════════════════════════════════════════════ */

void ie_kf_update(iekf_t *f, const iekf_obs_t *obs)
{
    if (!f->s.initialized || obs->n == 0) return;

    int M = obs->n;

    /* ── 1. Innovation ── */
    float y_tilde[IEKF_OBS_MAX];
    for (int i = 0; i < M; i++)
        y_tilde[i] = obs->z[i] - obs->h[i];

    /* ── 2. S = H·Σ·Hᵀ + R ── */
    float PHt[IEKF_N * IEKF_OBS_MAX];
    float HT[IEKF_N * IEKF_OBS_MAX];
    mat_transpose(M, IEKF_N, obs->H, HT);
    mat_mul_NN_NM(IEKF_N, M, f->s.Sigma, HT, PHt);

    float HSigmaHt[IEKF_OBS_MAX * IEKF_OBS_MAX];
    mat_mul_MN_NM(M, IEKF_N, obs->H, PHt, HSigmaHt);

    float S[IEKF_OBS_MAX * IEKF_OBS_MAX];
    memcpy(S, HSigmaHt, sizeof(float) * (size_t)(M*M));
    for (int i = 0; i < M; i++)
        S[i*M+i] += obs->R_diag[i];

    /* 条件数阻尼 */
    float trace_S = 0.0f;
    for (int i = 0; i < M; i++) trace_S += S[i*M+i];
    float damp = IEKF_CHOL_DAMP * trace_S / (float)M;
    for (int i = 0; i < M; i++) S[i*M+i] += damp;

    /* ── 3. S⁻¹ ── */
    float Sinv[IEKF_OBS_MAX * IEKF_OBS_MAX];
    if (mat_inv_cholesky(M, S, Sinv) != 0) return;

    /* ── 4. K = PHt · S⁻¹  (IEKF_N × M) ── */
    float K[IEKF_N * IEKF_OBS_MAX];
    memset(K, 0, sizeof(float) * (size_t)(IEKF_N * M));
    for (int i = 0; i < IEKF_N; i++)
        for (int k = 0; k < M; k++)
            for (int j = 0; j < M; j++)
                K[i*M+j] += PHt[i*M+k] * Sinv[k*M+j];

    /* ── 5. δx = K · ỹ ── */
    float dx[IEKF_N];
    mat_mul_NM_M1(IEKF_N, M, K, y_tilde, dx);

    /* ── 6. 状态注入 ── */
    float xi_corr[3] = { dx[0], dx[1], dx[2] };
    float dR_corr[9];
    so3_exp(xi_corr, dR_corr);

    float R_new[9];
    mat33_mul(f->x.R, dR_corr, R_new);
    memcpy(f->x.R, R_new, sizeof(R_new));

    f->x.v[0] += dx[3];  f->x.v[1] += dx[4];  f->x.v[2] += dx[5];
    f->x.P[0] += dx[6];  f->x.P[1] += dx[7];  f->x.P[2] += dx[8];

    /* ── 7. 协方差更新 (Joseph) ── */
    float IKH[IEKF_N * IEKF_N];
    mat_I_sub_AB(IEKF_N, M, K, obs->H, IKH);

    float Sigma_temp[IEKF_N * IEKF_N];
    mat_mul_NN(IEKF_N, IKH, f->s.Sigma, Sigma_temp);

    float IKH_T[IEKF_N * IEKF_N];
    mat_transpose(IEKF_N, IEKF_N, IKH, IKH_T);
    mat_mul_NN(IEKF_N, Sigma_temp, IKH_T, f->s.Sigma);

    /* + K·R·Kᵀ */
    float KR[IEKF_N * IEKF_OBS_MAX];
    for (int i = 0; i < IEKF_N; i++)
        for (int j = 0; j < M; j++)
            KR[i*M+j] = K[i*M+j] * obs->R_diag[j];

    for (int i = 0; i < IEKF_N; i++)
        for (int j = 0; j < IEKF_N; j++) {
            float s = 0.0f;
            for (int k = 0; k < M; k++)
                s += KR[i*M+k] * K[j*M+k];
            f->s.Sigma[i*IEKF_N+j] += s;
        }

    /* 对称化 */
    for (int i = 0; i < IEKF_N; i++)
        for (int j = i+1; j < IEKF_N; j++) {
            float avg = (f->s.Sigma[i*IEKF_N+j] + f->s.Sigma[j*IEKF_N+i]) * 0.5f;
            f->s.Sigma[i*IEKF_N+j] = avg;
            f->s.Sigma[j*IEKF_N+i] = avg;
        }

    /* ── 8. 协方差限幅 ── */
    for (int i = 0; i < 3; i++) {
        if (f->s.Sigma[i*IEKF_N+i] < IEKF_P_MIN)     f->s.Sigma[i*IEKF_N+i] = IEKF_P_MIN;
        if (f->s.Sigma[i*IEKF_N+i] > IEKF_P_MAX_ATT) f->s.Sigma[i*IEKF_N+i] = IEKF_P_MAX_ATT;
    }
    for (int i = 3; i < 6; i++) {
        if (f->s.Sigma[i*IEKF_N+i] < IEKF_P_MIN)     f->s.Sigma[i*IEKF_N+i] = IEKF_P_MIN;
        if (f->s.Sigma[i*IEKF_N+i] > IEKF_P_MAX_VEL) f->s.Sigma[i*IEKF_N+i] = IEKF_P_MAX_VEL;
    }
    for (int i = 6; i < 9; i++) {
        if (f->s.Sigma[i*IEKF_N+i] < IEKF_P_MIN)     f->s.Sigma[i*IEKF_N+i] = IEKF_P_MIN;
        if (f->s.Sigma[i*IEKF_N+i] > IEKF_P_MAX_POS) f->s.Sigma[i*IEKF_N+i] = IEKF_P_MAX_POS;
    }
}


/* ═══════════════════════════════════════════════════════════════
 *  TOF 安装校准 — 手动标定辅助
 *
 *  原理:
 *    1. TOF 16 区距离 × body 系方向 → N 个 body 系 3D 点 (地面采样)
 *    2. 最小二乘平面拟合 → n_tof (body 系向上的法向量)
 *    3. IEKF R 矩阵 → n_imu = [R[6], R[7], R[8]] (body 系向上方向)
 *    4. 比较两者: roll/pitch 差 → yaw 安装角有误差
 *    5. 调整 TOF_MOUNT_YAW_DEG 直到 n_tof ≈ n_imu
 *
 *  需要机体有倾斜 (>=3°) 才能观测 yaw 误差.
 *  调用频率: 1~10Hz 即可, 手动标定时使用.
 * ═══════════════════════════════════════════════════════════════ */

/* 3x3 线性系统求解 (高斯消元, 用于平面拟合) */
static int solve_3x3(const float A[9], const float b[3], float x[3])
{
    float M[12];   /* 增广矩阵 [A|b], 行主序, 每行 4 列 */

    for (int i = 0; i < 3; i++) {
        M[i*4+0] = A[i*3+0];
        M[i*4+1] = A[i*3+1];
        M[i*4+2] = A[i*3+2];
        M[i*4+3] = b[i];
    }

    /* 前向消元 (部分选主元) */
    for (int col = 0; col < 3; col++) {
        int    pivot = col;
        float  vmax  = fabsf(M[col*4+col]);
        for (int row = col+1; row < 3; row++) {
            float v = fabsf(M[row*4+col]);
            if (v > vmax) { vmax = v; pivot = row; }
        }
        if (vmax < 1e-12f) return -1;

        if (pivot != col) {
            for (int j = 0; j < 4; j++) {
                float t = M[col*4+j];
                M[col*4+j] = M[pivot*4+j];
                M[pivot*4+j] = t;
            }
        }

        float diag = M[col*4+col];
        for (int row = col+1; row < 3; row++) {
            float f = M[row*4+col] / diag;
            for (int j = col; j < 4; j++)
                M[row*4+j] -= f * M[col*4+j];
        }
    }

    /* 回代 */
    x[2] = M[2*4+3] / M[2*4+2];
    x[1] = (M[1*4+3] - M[1*4+2]*x[2]) / M[1*4+1];
    x[0] = (M[0*4+3] - M[0*4+2]*x[2] - M[0*4+1]*x[1]) / M[0*4+0];
    return 0;
}

void iekf_tof_calibrate(iekf_tof_cal_t *cal, const iekf_t *f, const tof_data_t *tof)
{
    memset(cal, 0, sizeof(*cal));

    if (!tof || !tof->fresh || !f->s.initialized) return;

    /* 1. 收集有效 TOF 3D 点 (body 系) */
    float px[TOF_N_ZONES], py[TOF_N_ZONES], pz[TOF_N_ZONES];
    int   n = 0;

    for (int k = 0; k < TOF_N_ZONES; k++) {
        if (tof->status[k] != 5U && tof->status[k] != 9U) continue;
        if (tof->dist_mm[k] <= 0) continue;

        float d  = (float)tof->dist_mm[k] * 0.1f;    /* mm -> cm */
        float *r = s_tof_r_body[k];

        /* 跳过异常投影 */
        float proj = f->x.R[6]*r[0] + f->x.R[7]*r[1] + f->x.R[8]*r[2];
        if (proj < 0.01f) continue;

        px[n] = r[0] * d;
        py[n] = r[1] * d;
        pz[n] = r[2] * d;
        n++;
    }
    cal->n_valid = n;
    if (n < 4) return;

    /* 2. 最小二乘平面拟合: solve (P'P).nhat = P'.1 */
    /*    过原点? 不: 平面 nhat.p = 1, 然后归一化法向量 */
    float A[9] = {0};   /* P'P, 3x3 symmetric */
    float b[3] = {0};   /* P'.[1,...,1]' = [sum_x, sum_y, sum_z] */

    for (int i = 0; i < n; i++) {
        float x = px[i], y = py[i], z = pz[i];
        A[0] += x*x;  A[1] += x*y;  A[2] += x*z;
        A[3] += y*x;  A[4] += y*y;  A[5] += y*z;
        A[6] += z*x;  A[7] += z*y;  A[8] += z*z;
        b[0] += x;  b[1] += y;  b[2] += z;
    }

    float nhat[3];
    if (solve_3x3(A, b, nhat) != 0) return;

    /* 归一化 -> body 系单位法向量 (指向上方) */
    float nn = sqrtf(nhat[0]*nhat[0] + nhat[1]*nhat[1] + nhat[2]*nhat[2]);
    if (nn < 1e-10f) return;
    float n_tof[3] = { nhat[0]/nn, nhat[1]/nn, nhat[2]/nn };

    /* 3. IMU 参考: body 系向上方向 = R'.(0,0,1) = [R[6],R[7],R[8]] */
    float n_imu[3] = { f->x.R[6], f->x.R[7], f->x.R[8] };
    float nim     = sqrtf(n_imu[0]*n_imu[0] + n_imu[1]*n_imu[1] + n_imu[2]*n_imu[2]);
    if (nim < 1e-10f) return;
    n_imu[0] /= nim;  n_imu[1] /= nim;  n_imu[2] /= nim;

    /* 4. Roll/Pitch 对比 (FLU: roll=atan2(ny,nz), pitch=-atan2(nx, sqrt(ny^2+nz^2))) */
    float roll_tof  = atan2f(n_tof[1], n_tof[2]);
    float pitch_tof = -atan2f(n_tof[0], sqrtf(n_tof[1]*n_tof[1] + n_tof[2]*n_tof[2]));

    float roll_imu  = atan2f(n_imu[1], n_imu[2]);
    float pitch_imu = -atan2f(n_imu[0], sqrtf(n_imu[1]*n_imu[1] + n_imu[2]*n_imu[2]));

    cal->tof_roll_deg  = roll_tof  * (180.0f / PI_F);
    cal->tof_pitch_deg = pitch_tof * (180.0f / PI_F);
    cal->iekf_roll_deg  = roll_imu  * (180.0f / PI_F);
    cal->iekf_pitch_deg = pitch_imu * (180.0f / PI_F);

    /* 5. Yaw 误差: XY 平面内 n_tof vs n_imu 的角差 */
    float cross_xy = n_tof[0]*n_imu[1] - n_tof[1]*n_imu[0];
    float dot_xy   = n_tof[0]*n_imu[0] + n_tof[1]*n_imu[1];
    cal->yaw_err_deg = atan2f(cross_xy, dot_xy) * (180.0f / PI_F);

    /* 机体倾斜幅度 (用于判断 yaw 可观性) */
    float tilt = sqrtf(n_imu[0]*n_imu[0] + n_imu[1]*n_imu[1]);
    cal->tilt_deg = asinf(tilt > 1.0f ? 1.0f : tilt) * (180.0f / PI_F);

    cal->valid = (cal->tilt_deg >= 3.0f) ? 1 : 0;
}
