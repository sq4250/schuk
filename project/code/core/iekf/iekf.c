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

/* SO(3) 指数映射: exp(φ^)  (Rodrigues), 列主序输出 (与现有 so3_exp 一致) */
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
    /* W² = W·W */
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
 *  矩阵运算 (N×N, 9×N, N×9)
 * ═══════════════════════════════════════════════════════════════ */

/* B(N×M) = A(N×M)ᵀ  (通用, 行主序) */
static void mat_transpose(int rows, int cols, const float *A, float *B)
{
    for (int i = 0; i < rows; i++)
        for (int j = 0; j < cols; j++)
            B[j*rows + i] = A[i*cols + j];
}

/* C(9×9) = A(9×9) · B(9×9)  (行主序) */
static void mat_9x9_mul(const float A[81], const float B[81], float C[81])
{
    memset(C, 0, 81 * sizeof(float));
    for (int i = 0; i < 9; i++)
        for (int k = 0; k < 9; k++)
            for (int j = 0; j < 9; j++)
                C[i*9+j] += A[i*9+k] * B[k*9+j];
}

/* C(9×N) = A(9×9) · B(9×N)  (行主序) */
static void mat_9x9_mul_9xN(int N, const float A[81], const float *B, float *C)
{
    memset(C, 0, (size_t)(9*N) * sizeof(float));
    for (int i = 0; i < 9; i++)
        for (int k = 0; k < 9; k++)
            for (int j = 0; j < N; j++)
                C[i*N+j] += A[i*9+k] * B[k*N+j];
}

/* C(N×9) = A(N×9) · B(9×9)  (行主序) */
static void mat_Nx9_mul_9x9(int N, const float *A, const float B[81], float *C)
{
    memset(C, 0, (size_t)(N*9) * sizeof(float));
    for (int i = 0; i < N; i++)
        for (int k = 0; k < 9; k++)
            for (int j = 0; j < 9; j++)
                C[i*9+j] += A[i*9+k] * B[k*9+j];
}

/* D(N×N) = A(N×9) · B(9×N)  (行主序) */
static void mat_Nx9_mul_9xN(int N, const float *A, const float *B, float *D)
{
    memset(D, 0, (size_t)(N*N) * sizeof(float));
    for (int i = 0; i < N; i++)
        for (int k = 0; k < 9; k++)
            for (int j = 0; j < N; j++)
                D[i*N+j] += A[i*9+k] * B[j*9+k];    /* B(j,k) = Bᵀ(k,j) */
}

/* y(9) = A(9×N) · x(N) */
static void mat_9xN_mul_Nx1(int N, const float *A, const float *x, float y[9])
{
    memset(y, 0, 9 * sizeof(float));
    for (int i = 0; i < 9; i++)
        for (int j = 0; j < N; j++)
            y[i] += A[i*N+j] * x[j];
}

/* C(9×9) = I - A(9×N) · B(N×9) */
static void mat_9x9_sub_9xN_mul_Nx9(int N, const float *A, const float *B, float C[81])
{
    /* C = I */
    memset(C, 0, 81 * sizeof(float));
    for (int i = 0; i < 9; i++) C[i*9+i] = 1.0f;

    /* C -= A·B */
    for (int i = 0; i < 9; i++)
        for (int k = 0; k < N; k++)
            for (int j = 0; j < 9; j++)
                C[i*9+j] -= A[i*N+k] * B[k*9+j];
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
        y[i] = s / L[i*N+N-1];  /* 实际上 s / L[i*N+i] */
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

    /* 对每一列解: S·x = e_j */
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

/* 16 区 body 系出射方向 (单位向量, 预计算一次) */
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
     *  安装变换 R_s2b:
     *    sensor +Z (光轴朝场景) → body −Z (朝下)
     *    sensor XY → body XY, 绕 body Z 旋转 TOF_MOUNT_YAW_DEG
     *
     *    R_s2b = Rz(yaw) · diag(1, 1, −1)
     *          = [[c,−s,0],[s,c,0],[0,0,−1]]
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

            /* r_sensor = normalize(tan(tx), tan(ty), 1) */
            float sx = tanf(tx);
            float sy_ = tanf(ty);
            float sn = sqrtf(sx*sx + sy_*sy_ + 1.0f);

            /* R_s2b · r_sensor:
             *   Z→−Z: body_z = −sensor_z = −1/sn
             *   XY: 绕 body Z 旋转 TOF_MOUNT_YAW_DEG
             *
             *   body = [[c,−s,0],[s,c,0],[0,0,−1]] · [sx, sy, 1]ᵀ / sn */
            float bx = sx / sn;
            float by = sy_ / sn;
            s_tof_r_body[k][0] = cy * bx - sy * by;   /* body X */
            s_tof_r_body[k][1] = sy * bx + cy * by;   /* body Y */
            s_tof_r_body[k][2] = -1.0f / sn;          /* body Z (朝下) */
        }
    }
    s_tof_r_ready = 1;
}


/* ═══════════════════════════════════════════════════════════════
 *  四元数 → 欧拉角
 * ═══════════════════════════════════════════════════════════════ */

static void quat_to_euler(const float q[4], float *roll, float *pitch, float *yaw)
{
    float q0 = q[0], q1 = q[1], q2 = q[2], q3 = q[3];
    *roll  = atan2f(q0*q1 + q2*q3, 0.5f - q1*q1 - q2*q2);
    float sp = 2.0f * (q0*q2 - q1*q3);
    if (sp >  1.0f) sp =  1.0f;
    if (sp < -1.0f) sp = -1.0f;
    *pitch = asinf(sp);
    *yaw   = atan2f(q1*q2 + q0*q3, 0.5f - q2*q2 - q3*q3);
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

    /* R_body→world = Rz(0)·Ry(pitch)·Rx(roll)  (列主序) */
    f->x.R[0] = cp;            f->x.R[3] = sp*sr;         f->x.R[6] = sp*cr;
    f->x.R[1] = 0.0f;          f->x.R[4] = cr;            f->x.R[7] = -sr;
    f->x.R[2] = -sp;           f->x.R[5] = cp*sr;         f->x.R[8] = cp*cr;

    /* 初始位置 */
    f->x.v[0] = 0.0f;  f->x.v[1] = 0.0f;  f->x.v[2] = 0.0f;
    f->x.P[0] = 0.0f;  f->x.P[1] = 0.0f;  f->x.P[2] = P0_z;

    /* 初始协方差 (行主序, diag) */
    float *S = f->s.Sigma;
    S[0*9+0] = S[1*9+1] = S[2*9+2] = IEKF_P0_ATT;
    S[3*9+3] = S[4*9+4] = S[5*9+5] = IEKF_P0_VEL;
    S[6*9+6] = S[7*9+7] = IEKF_P0_POS_XY;
    S[8*9+8] = IEKF_P0_POS_Z;

    f->s.initialized = 1;
}


/* ═══════════════════════════════════════════════════════════════
 *  预测步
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
    so3_exp(phi, dR);                       /* dR: row-major */

    float R_pred[9];
    mat33_mul(f->x.R, dR, R_pred);          /* R_pred = R · dR */

    /* 加速度计 cm/s² */
    float axc = ax * G_CMSS;
    float ayc = ay * G_CMSS;
    float azc = az * G_CMSS;

    /* ── 2. 世界加速度: a_world = a_b.z · R_pred[:,2] (推力纯 body-Z) ── */
    /* R_pred[:,2] = 第三列 = R_pred[6], R_pred[7], R_pred[8] (行主序) */
    float a_world[3] = {
        azc * R_pred[6],
        azc * R_pred[7],
        azc * R_pred[8]
    };

    /* 世界总加速度: a_ext = a_world + g_w */
    float a_ext[3] = {
        a_world[0],
        a_world[1],
        a_world[2] - G_CMSS     /* g_w = [0, 0, -g] */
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
    /* F = I + A·Δt
     * A = [ −ω^      0   0  ]
     *     [ (R·a)^   0   0  ]
     *     [   0      I   0  ]
     *
     * (R·a)^ 行主序: a_body_hat (即 a_b 的反对称, 只取 az 分量)
     *   R·a = a_b.z · R[:,2] (在body系, 推力的世界投影)
     *
     *   但在误差状态中 (R̂·a_b)^ 是世界系中的反对称,
     *   即 (a_world_hat) = azc * R_pred[:,2] 的反对称
     */
    float Wa[9];  /* (R·a)^ = (a_world)^ 因为 R·a_b = a_world */
    hat(a_world, Wa);

    /* F = I + A·dt  (9×9 行主序) */
    float F[81];
    memset(F, 0, sizeof(F));

    /* 行 0-2: 左上 = I−ω^·dt, 右上=0, 右下=0 */
    float Wh[9];
    float wv[3] = {gx, gy, gz};
    hat(wv, Wh);

    F[0*9+0] = 1.0f - Wh[0]*dt;  F[0*9+1] =      - Wh[1]*dt;  F[0*9+2] =      - Wh[2]*dt;
    F[1*9+0] =      - Wh[3]*dt;  F[1*9+1] = 1.0f - Wh[4]*dt;  F[1*9+2] =      - Wh[5]*dt;
    F[2*9+0] =      - Wh[6]*dt;  F[2*9+1] =      - Wh[7]*dt;  F[2*9+2] = 1.0f - Wh[8]*dt;

    /* 行 3-5: 左下 = Wa·dt, 中=I, 右=0 */
    F[3*9+0] = Wa[0]*dt;  F[3*9+1] = Wa[1]*dt;  F[3*9+2] = Wa[2]*dt;
    F[4*9+0] = Wa[3]*dt;  F[4*9+1] = Wa[4]*dt;  F[4*9+2] = Wa[5]*dt;
    F[5*9+0] = Wa[6]*dt;  F[5*9+1] = Wa[7]*dt;  F[5*9+2] = Wa[8]*dt;
    F[3*9+3] = 1.0f;  F[4*9+4] = 1.0f;  F[5*9+5] = 1.0f;

    /* 行 6-8: 左下=½Wa·dt², 中=½Wa·dt²... no.
     * Actually: F[6:8, 3:5] = I·dt, F[6:8, 6:8] = I
     */
    F[6*9+3] = dt;   F[7*9+4] = dt;   F[8*9+5] = dt;
    F[6*9+6] = 1.0f; F[7*9+7] = 1.0f; F[8*9+8] = 1.0f;

    /* Σ_pred = F·Σ·Fᵀ */
    float F_Sigma[81], FT[81], Sigma_pred[81];
    mat_9x9_mul(F, f->s.Sigma, F_Sigma);
    mat_transpose(9, 9, F, FT);
    mat_9x9_mul(F_Sigma, FT, Sigma_pred);

    /* + Q (离散, 对角近似) */
    float qw = f->s.gyro_noise * dt;
    float qa = f->s.acc_noise  * dt;
    Sigma_pred[0*9+0] += qw;  Sigma_pred[1*9+1] += qw;  Sigma_pred[2*9+2] += qw;
    Sigma_pred[3*9+3] += qa;  Sigma_pred[4*9+4] += qa;  Sigma_pred[5*9+5] += qa;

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

    /* R̂ 第三行 (row-major: R[2*3+0]=R[6], R[2*3+1]=R[7], R[2*3+2]=R[8]) */
    float R20 = f->x.R[6], R21 = f->x.R[7], R22 = f->x.R[8];
    float Pz  = f->x.P[2];
    float S_diag = f->s.Sigma[8*9+8] + IEKF_R_TOF;  /* Σ_Pzz + σ_tof² */

    float raw_sum  = 0.0f;
    int   raw_cnt  = 0;

    for (int k = 0; k < TOF_N_ZONES && obs->n < IEKF_OBS_MAX; k++) {
        /* 状态检查 */
        if (tof->status[k] != 5U && tof->status[k] != 9U) continue;
        if (tof->dist_mm[k] <= 0) continue;

        float dist = (float)tof->dist_mm[k] * 0.1f;   /* mm → cm */
        float *r   = s_tof_r_body[k];

        /* proj_k = R̂₂ · r_k */
        float proj = R20*r[0] + R21*r[1] + R22*r[2];
        if (proj < 0.01f) continue;   /* 投影异常 (传感器朝天?) */

        /* d_pred = (ground_z − P̂z) / proj,  ground_z=0 */
        float inv_proj = 1.0f / proj;
        float d_pred   = -Pz * inv_proj;     /* =-P̂z/proj */

        /* χ² 检验 */
        float yk = dist - d_pred;
        float Sk = S_diag * inv_proj * inv_proj + IEKF_R_TOF;
        float chi2 = yk * yk / (Sk + IEKF_EPS);
        if (chi2 > IEKF_CHI2_99_1DOF) continue;

        /* ── 填充观测 ── */
        int n = obs->n;
        obs->z[n] = dist;
        obs->h[n] = d_pred;
        obs->R_diag[n] = IEKF_R_TOF;

        /* H_tof (1×9):  ∂d/∂ξ 1×3,  ∂d/∂δv=0,  ∂d/∂δP=[0,0,−1/proj] */
        float *H = &obs->H[n * IEKF_N];

        /* 雅可比对 ξ: ∂d/∂ξ = −(d_pred/proj) · rkᵀ · ∂(R̂₂rₖ)/∂ξ
         * ∂(R̂₂)/∂ξ = [0,R22,-R21; -R22,0,R20; R21,-R20,0] 的行方向
         * rkᵀ · ∂(R̂₂)/∂ξ = [rk·col1, rk·col2, rk·col3]
         */
        float sf = d_pred * inv_proj;  /* = -Pz / proj² */
        H[0] = -sf * (0.0f*r[0] - R22*r[1] + R21*r[2]);    /* -rkᵀ · col1 */
        H[1] = -sf * (R22*r[0] + 0.0f*r[1] - R20*r[2]);    /* -rkᵀ · col2 */
        H[2] = -sf * (-R21*r[0] + R20*r[1] + 0.0f*r[2]);   /* -rkᵀ · col3 */
        H[3] = 0.0f;  H[4] = 0.0f;  H[5] = 0.0f;           /* ∂d/∂δv = 0 */
        H[6] = 0.0f;  H[7] = 0.0f;  H[8] = -inv_proj;      /* ∂d/∂δP = [0,0,−1/proj] */

        raw_sum += dist; raw_cnt++;
        obs->n++;
    }

    if (raw_cnt > 0)
        f->s.tof_raw_cm = raw_sum / (float)raw_cnt;
}


/* ── 视觉区块: V 视线 (u_b) + V 切向 (t_b) ── */
/* cam系射线 → body系: out = R_cb · [rx, ry, rz] (R_cb 列主序) */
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
    /* ── 融合双路 V: 置信度加权 ── */
    if (!vis_a && !vis_b) return;

    float u_b[3], t_b[3];
    float vc[2], vd[2];       /* center_ray, direction (合并后) */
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

    /* 选主相机 R_cb (双路→优先 A, 单路→有哪路用哪路) */
    const float *R_cb = ha ? R_cam_body_a : R_cam_body_b;

    /* ── V 视线 u_b: cam系视线 → body系 ── */
    float r2_c = vc[0]*vc[0] + vc[1]*vc[1];
    float rz_c  = (r2_c < 1.0f) ? sqrtf(1.0f - r2_c) : 0.0f;
    if (rz_c < 0.001f) return;

    cam_ray_to_body(R_cb, vc[0], vc[1], rz_c, u_b);
    /* u_b 已是单位向量 (旋转保持模长) */

    /* ── V 切向 t_b: tip−center cam差分 → body系 ── */
    float rx_tip = vc[0] + vd[0], ry_tip = vc[1] + vd[1];
    float r2_t   = rx_tip*rx_tip + ry_tip*ry_tip;
    float rz_tip = (r2_t < 1.0f) ? sqrtf(1.0f - r2_t) : 0.0f;

    float center_b[3], tip_b[3];
    cam_ray_to_body(R_cb, vc[0],   vc[1],   rz_c,   center_b);
    cam_ray_to_body(R_cb, rx_tip,  ry_tip,  rz_tip, tip_b);

    float tbx = tip_b[0] - center_b[0];
    float tby = tip_b[1] - center_b[1];
    float tn  = sqrtf(tbx*tbx + tby*tby);
    if (tn < 0.001f) return;   /* 无切向信息 */

    t_b[0] = tbx / tn;
    t_b[1] = tby / tn;
    t_b[2] = 0.0f;              /* V 在地面, 水平方向 → bodyZ分量=0 */

    /* ── p_w: V 中心世界坐标 = car.pos + V_offset (此处作近似) ── */
    /* car.pos 在 cm, 转换到 m... 不, 内部是 cm, car 也是 cm */
    float p_w[3];
    if (car) {
        p_w[0] = car->pos_x;    /* cm */
        p_w[1] = car->pos_y;    /* cm */ /* NWU: pos_x=北=world_X, pos_y=西=world_Y */
        p_w[2] = 0.0f;          /* 箭头在水平地面上 */
    } else {
        return;   /* 无 car 数据, 无法建立世界基准 */
    }

    /* ── t_w: V 方向世界向量 (水平) ── */
    float vy = car->yaw + V_YAW_OFFSET_DEG * (PI_F / 180.0f);
    float t_w[3] = { cosf(vy), sinf(vy), 0.0f };

    /* ── 观测预测 ── */
    /* R̂ᵀ = R̂ 的转置 */
    float RT[9];
    mat33_transpose(f->x.R, RT);

    /* D = ‖p_w − P̂‖ */
    float dx = p_w[0] - f->x.P[0];
    float dy = p_w[1] - f->x.P[1];
    float dz = p_w[2] - f->x.P[2];
    float D  = sqrtf(dx*dx + dy*dy + dz*dz);
    if (D < 1.0f) D = 1.0f;

    float inv_D = 1.0f / D;
    float u_w[3] = { dx*inv_D, dy*inv_D, dz*inv_D };

    /* u_pred = R̂ᵀ · u_w */
    float u_pred[3];
    u_pred[0] = RT[0]*u_w[0] + RT[1]*u_w[1] + RT[2]*u_w[2];
    u_pred[1] = RT[3]*u_w[0] + RT[4]*u_w[1] + RT[5]*u_w[2];
    u_pred[2] = RT[6]*u_w[0] + RT[7]*u_w[1] + RT[8]*u_w[2];

    /* t_pred = R̂ᵀ · t_w */
    float t_pred[3];
    t_pred[0] = RT[0]*t_w[0] + RT[1]*t_w[1] + RT[2]*t_w[2];
    t_pred[1] = RT[3]*t_w[0] + RT[4]*t_w[1] + RT[5]*t_w[2];
    t_pred[2] = RT[6]*t_w[0] + RT[7]*t_w[1] + RT[8]*t_w[2];

    /* ── V 视线块 (3D 测量, 有效2D) ── */
    if (obs->n + 3 <= IEKF_OBS_MAX) {
        int n = obs->n;
        float u_hat[9], t_hat[9];

        for (int i = 0; i < 3; i++) {
            obs->z[n+i] = u_b[i];
            obs->h[n+i] = u_pred[i];
            obs->R_diag[n+i] = IEKF_R_U;
        }

        /* H_u:  ∂u/∂ξ = −(u_pred)^,  ∂u/∂δv=0₃,  ∂u/∂δP = −R̂ᵀ·(I−u_w·u_wᵀ)/D */
        hat(u_pred, u_hat);

        for (int i = 0; i < 3; i++) {
            float *H = &obs->H[(n+i) * IEKF_N];
            for (int j = 0; j < 3; j++)
                H[j] = -u_hat[i*3+j];           /* ∂u_i/∂ξ_j */
            H[3] = 0.0f; H[4] = 0.0f; H[5] = 0.0f;  /* ∂u/∂δv = 0 */
            /* ∂u/∂δP = −R̂ᵀ·(I−u_w·u_wᵀ)/D */
            for (int j = 0; j < 3; j++) {
                float idot = (i == j) ? 1.0f : 0.0f;  /* δ_ij */
                H[6+j] = -(RT[i*3+j] - RT[i*3+0]*u_w[0]*u_w[j]
                                      - RT[i*3+1]*u_w[1]*u_w[j]
                                      - RT[i*3+2]*u_w[2]*u_w[j]) * inv_D;
            }
        }
        obs->n += 3;
    }

    /* ── V 切向块 (3D 测量, 有效2D) ── */
    if (obs->n + 3 <= IEKF_OBS_MAX) {
        int n = obs->n;
        hat(t_pred, t_hat);   /* reuse from above, actually we need t_hat */

        for (int i = 0; i < 3; i++) {
            obs->z[n+i] = t_b[i];
            obs->h[n+i] = t_pred[i];
            obs->R_diag[n+i] = IEKF_R_T;
        }

        /* H_t:  ∂t/∂ξ = −(t_pred)^,  ∂t/∂δv=0₃,  ∂t/∂δP=0₃ */
        for (int i = 0; i < 3; i++) {
            float *H = &obs->H[(n+i) * IEKF_N];
            hat(t_pred, t_hat); /* need per-row */
            for (int j = 0; j < 3; j++)
                H[j] = -t_hat[i*3+j];           /* ∂t_i/∂ξ_j */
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
    (void)az;   /* 未使用 (预测中用) */

    /* 自适应判断: 悬停时强约束, 机动时退出 */
    float a_lat = sqrtf(ax*ax + ay*ay);

    if (gyro_norm > LATERAL_GYRO_THRESH || a_lat > LATERAL_ACC_THRESH * 3.0f)
        return;   /* 大机动, 侧向力不可信 */

    /* 平滑过渡权重 [0, 1] */
    float w;
    if (a_lat < LATERAL_ACC_THRESH)
        w = 1.0f;
    else if (a_lat > LATERAL_ACC_THRESH * 2.0f)
        w = 0.0f;
    else
        w = (LATERAL_ACC_THRESH * 2.0f - a_lat) / LATERAL_ACC_THRESH;

    float r_val = w*IEKF_R_LAT_S + (1.0f-w)*IEKF_R_LAT_L;
    if (r_val > 1e5f) return;   /* 完全退化 */

    /* g_w_in_body = R̂ᵀ · g_w = R̂ᵀ · [0, 0, −g]  */
    /* R̂ᵀ = R̂ 的转置 (行主序) */
    float RT[9];
    mat33_transpose(f->x.R, RT);

    /* g_w_in_body = RT · [0, 0, -G_CMSS]
     * 即: -G_CMSS · RT[:,2] = -G_CMSS · [RT[2], RT[5], RT[8]]ᵀ
     *    = -G_CMSS · [R[6], R[7], R[8]]ᵀ   (RT[:,2] = R[2,:]ᵀ)
     */
    float gw_b[3] = {
        -G_CMSS * f->x.R[6],     /* RT[0·3+2] = AT[2] = R[2·3+0] = R[6] */
        -G_CMSS * f->x.R[7],
        -G_CMSS * f->x.R[8]
    };

    /* ax, ay 是 cm/s² 单位 */
    float ax_cm = ax * G_CMSS;
    float ay_cm = ay * G_CMSS;

    /* h_xy = a_b.xy − [R̂ᵀ·g_w]_xy */
    float hx = ax_cm - gw_b[0];
    float hy = ay_cm - gw_b[1];

    /* 虚拟测量: z = [0, 0] */
    if (obs->n + 2 > IEKF_OBS_MAX) return;
    int n = obs->n;

    obs->z[n+0] = 0.0f;
    obs->z[n+1] = 0.0f;
    obs->h[n+0] = hx;
    obs->h[n+1] = hy;
    obs->R_diag[n+0] = r_val;
    obs->R_diag[n+1] = r_val;

    /* H: ∂h_x/∂ξ = e₁ᵀ·(gw_b)^,  ∂h_y/∂ξ = e₂ᵀ·(gw_b)^ */
    float gw_hat[9];
    hat(gw_b, gw_hat);

    /* 行0: ∂h_x/∂ξ */
    float *H0 = &obs->H[n * IEKF_N];
    H0[0] = -gw_hat[0];  H0[1] = -gw_hat[1];  H0[2] = -gw_hat[2];
    H0[3] = 0.0f;  H0[4] = 0.0f;  H0[5] = 0.0f;
    H0[6] = 0.0f;  H0[7] = 0.0f;  H0[8] = 0.0f;

    /* 行1: ∂h_y/∂ξ */
    float *H1 = &obs->H[(n+1) * IEKF_N];
    H1[0] = -gw_hat[3];  H1[1] = -gw_hat[4];  H1[2] = -gw_hat[5];
    H1[3] = 0.0f;  H1[4] = 0.0f;  H1[5] = 0.0f;
    H1[6] = 0.0f;  H1[7] = 0.0f;  H1[8] = 0.0f;

    obs->n += 2;
}


/* ═══════════════════════════════════════════════════════════════
 *  IEKF 更新步
 * ═══════════════════════════════════════════════════════════════ */

void ie_kf_update(iekf_t *f, const iekf_obs_t *obs)
{
    if (!f->s.initialized || obs->n == 0) return;

    int N = obs->n;

    /* ── 1. Innovation ── */
    float y_tilde[IEKF_OBS_MAX];
    for (int i = 0; i < N; i++)
        y_tilde[i] = obs->z[i] - obs->h[i];

    /* ── 2. S = H·Σ·Hᵀ + R ── */
    /* H_Σ_Ht[N×N] = H(N×9) · Σ(9×9) · Hᵀ(9×N) */
    float HSigmaHt[IEKF_OBS_MAX * IEKF_OBS_MAX];

    /* PHt = Σ(9×9) · Hᵀ(9×N) */
    float PHt[9 * IEKF_OBS_MAX];
    /* Hᵀ = transpose of H (N×9 → 9×N) */
    float HT[9 * IEKF_OBS_MAX];
    mat_transpose(N, 9, obs->H, HT);
    mat_9x9_mul_9xN(N, f->s.Sigma, HT, PHt);

    /* H·PHt = H(N×9) · PHt(9×N) */
    mat_Nx9_mul_9xN(N, obs->H, PHt, HSigmaHt);

    /* S = HSigmaHt + R */
    float S[IEKF_OBS_MAX * IEKF_OBS_MAX];
    memcpy(S, HSigmaHt, sizeof(float) * (size_t)(N*N));
    for (int i = 0; i < N; i++)
        S[i*N+i] += obs->R_diag[i];

    /* 条件数阻尼 */
    float trace_S = 0.0f;
    for (int i = 0; i < N; i++) trace_S += S[i*N+i];
    float damp = IEKF_CHOL_DAMP * trace_S / (float)N;
    for (int i = 0; i < N; i++) S[i*N+i] += damp;

    /* ── 3. S⁻¹ ── */
    float Sinv[IEKF_OBS_MAX * IEKF_OBS_MAX];
    if (mat_inv_cholesky(N, S, Sinv) != 0) return;

    /* ── 4. K = PHt · S⁻¹   (9×N) ── */
    /* K = PHt(9×N) · Sinv(N×N) */
    float K[9 * IEKF_OBS_MAX];
    memset(K, 0, sizeof(float) * (size_t)(9*N));
    for (int i = 0; i < 9; i++)
        for (int k = 0; k < N; k++)
            for (int j = 0; j < N; j++)
                K[i*N+j] += PHt[i*N+k] * Sinv[k*N+j];

    /* ── 5. δx = K · ỹ ── */
    float dx[9];
    mat_9xN_mul_Nx1(N, K, y_tilde, dx);

    /* ── 6. 状态注入 ── */
    /* ξ_corr = dx[0:3] */
    float xi_corr[3] = { dx[0], dx[1], dx[2] };
    float dR_corr[9];
    so3_exp(xi_corr, dR_corr);

    /* R̂ = R̂_pred · exp(ξ_corr)   (右乘) */
    float R_new[9];
    mat33_mul(f->x.R, dR_corr, R_new);

    memcpy(f->x.R, R_new, sizeof(R_new));
    f->x.v[0] += dx[3];  f->x.v[1] += dx[4];  f->x.v[2] += dx[5];
    f->x.P[0] += dx[6];  f->x.P[1] += dx[7];  f->x.P[2] += dx[8];

    /* ── 7. 协方差更新 (Joseph): Σ = (I−KH)·Σ·(I−KH)ᵀ + K·R·Kᵀ ── */
    float IKH[81];
    mat_9x9_sub_9xN_mul_Nx9(N, K, obs->H, IKH);   /* IKH = I − K·H */

    /* Σ_temp = IKH · Σ */
    float Sigma_temp[81];
    mat_9x9_mul(IKH, f->s.Sigma, Sigma_temp);

    /* Σ = Sigma_temp · IKHᵀ */
    float IKH_T[81];
    mat_transpose(9, 9, IKH, IKH_T);
    mat_9x9_mul(Sigma_temp, IKH_T, f->s.Sigma);

    /* + K·R·Kᵀ */
    /* K·R:  K(9×N) · R(N×N diag) */
    float KR[9 * IEKF_OBS_MAX];
    for (int i = 0; i < 9; i++)
        for (int j = 0; j < N; j++)
            KR[i*N+j] = K[i*N+j] * obs->R_diag[j];

    for (int i = 0; i < 9; i++)
        for (int j = 0; j < 9; j++) {
            float s = 0.0f;
            for (int k = 0; k < N; k++)
                s += KR[i*N+k] * K[j*N+k];
            f->s.Sigma[i*9+j] += s;
        }

    /* 对称化 */
    for (int i = 0; i < 9; i++)
        for (int j = i+1; j < 9; j++) {
            float avg = (f->s.Sigma[i*9+j] + f->s.Sigma[j*9+i]) * 0.5f;
            f->s.Sigma[i*9+j] = avg;
            f->s.Sigma[j*9+i] = avg;
        }

    /* ── 8. 协方差限幅 ── */
    for (int i = 0; i < 3; i++) {
        if (f->s.Sigma[i*9+i] < IEKF_P_MIN)     f->s.Sigma[i*9+i] = IEKF_P_MIN;
        if (f->s.Sigma[i*9+i] > IEKF_P_MAX_ATT) f->s.Sigma[i*9+i] = IEKF_P_MAX_ATT;
    }
    for (int i = 3; i < 6; i++) {
        if (f->s.Sigma[i*9+i] < IEKF_P_MIN)     f->s.Sigma[i*9+i] = IEKF_P_MIN;
        if (f->s.Sigma[i*9+i] > IEKF_P_MAX_VEL) f->s.Sigma[i*9+i] = IEKF_P_MAX_VEL;
    }
    for (int i = 6; i < 9; i++) {
        if (f->s.Sigma[i*9+i] < IEKF_P_MIN)     f->s.Sigma[i*9+i] = IEKF_P_MIN;
        if (f->s.Sigma[i*9+i] > IEKF_P_MAX_POS) f->s.Sigma[i*9+i] = IEKF_P_MAX_POS;
    }
}
