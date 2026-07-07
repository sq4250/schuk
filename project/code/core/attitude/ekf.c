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

/* ── 矩阵快捷操作 ── */
static void set_eye(mat_t *m) {
    memset(m->data, 0, sizeof(float) * m->rows * m->cols);
    for (uint16_t i = 0; i < m->rows && i < m->cols; i++)
        m->data[i * m->cols + i] = 1.0f;
}


/* ================================================================
 *  EKF 核心
 * ================================================================ */

void ekf_init(ekf_t *f, float dt,
              float q_noise, float bias_noise, float acc_r,
              float acc_dir_thresh)
{
    memset(f, 0, sizeof(*f));
    f->dt              = dt;
    f->q_noise         = q_noise;
    f->bias_noise      = bias_noise;
    f->acc_r           = acc_r;
    f->acc_dir_thresh  = acc_dir_thresh;

    f->q[0] = 1.0f;  /* w=1 → 初始姿态为恒等四元数 */
    f->q[1] = 0.0f;  f->q[2] = 0.0f;  f->q[3] = 0.0f;

    /* P: 初始方差 */
    mat_t P; mat_init(&P, 6, 6, f->P);
    set_eye(&P);
    for (int i = 0; i < 4; i++) f->P[i * 6 + i] = 1e5f;  /* q 大方差 */
    f->P[4 * 6 + 4] = 100.0f;   /* bias 方差 */
    f->P[5 * 6 + 5] = 100.0f;

    /* Q: 填充对角线值(每步 update 再乘 dt) */
    f->Q_diag[0] = q_noise;  f->Q_diag[1] = q_noise;
    f->Q_diag[2] = q_noise;  f->Q_diag[3] = q_noise;
    f->Q_diag[4] = bias_noise;
    f->Q_diag[5] = bias_noise;

    /* R: 加速度计量测噪声 */
    f->R_diag[0] = acc_r;
    f->R_diag[1] = acc_r;
    f->R_diag[2] = acc_r;

    f->ok = 1;
}

void ekf_update(ekf_t *f,
                float gx, float gy, float gz,
                float ax, float ay, float az)
{
    if (!f || !f->ok) return;

    float dt = f->dt;
    float q0 = f->q[0], q1 = f->q[1], q2 = f->q[2], q3 = f->q[3];
    float bx = f->bias[0], by = f->bias[1];

    /* ── 1. 去零偏 ── */
    float wx = gx - bx;
    float wy = gy - by;
    float wz = gz - f->bias[2];  /* z 轴: 启动校准值, 不在线估计 */

    /* ── 2. 四元数预测 (1 阶积分 + 归一化) ── */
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

    /* ── 3. 构造 F 矩阵(线性化于当前四元数) ── */
    mat_t F; mat_init(&F, 6, 6, f->F);
    set_eye(&F);
    {
        float h = 0.5f * dt;
        /* 四元数对自身的偏导 ≡ 恒等(先占位, 后面叠加上去) */
        F.data[0 * 6 + 1] = -h * wx;   F.data[0 * 6 + 2] = -h * wy;   F.data[0 * 6 + 3] = -h * wz;
        F.data[1 * 6 + 0] =  h * wx;   F.data[1 * 6 + 2] =  h * wz;   F.data[1 * 6 + 3] = -h * wy;
        F.data[2 * 6 + 0] =  h * wy;   F.data[2 * 6 + 1] = -h * wz;   F.data[2 * 6 + 3] =  h * wx;
        F.data[3 * 6 + 0] =  h * wz;   F.data[3 * 6 + 1] =  h * wy;   F.data[3 * 6 + 2] = -h * wx;
        /* 零偏→四元数 耦合 (右上4×2) */
        F.data[0 * 6 + 4] =  h * q1;   F.data[0 * 6 + 5] =  h * q2;
        F.data[1 * 6 + 4] = -h * q0;   F.data[1 * 6 + 5] =  h * q3;
        F.data[2 * 6 + 4] = -h * q3;   F.data[2 * 6 + 5] = -h * q0;
        F.data[3 * 6 + 4] =  h * q2;   F.data[3 * 6 + 5] = -h * q1;
    }

    /* ── 4. P = F·P·F' + Q ── */
    mat_t P;  mat_init(&P,  6, 6, f->P);
    mat_t T1; mat_init(&T1, 6, 6, f->tmp6x6);
    {
        float ft_buf[36] = {0};
        mat_t FT2; mat_init(&FT2, 6, 6, ft_buf);
        mat_trans(&F, &FT2);
        mat_mul(&F, &P, &T1);
        mat_mul(&T1, &FT2, &P);

        /* + Q 对角直接加, 避免 6×6 临时矩阵溢出 */
        for (int i = 0; i < 6; i++) P.data[i * 6 + i] += f->Q_diag[i] * dt;
    }

    /* ── 5. 加速度计修正 ── */
    {
        f->gate_trig = 0;  /* 本周期复位 */

        float an = rsqrt(ax*ax + ay*ay + az*az);
        /* 自由落体/传感器错误保护 */
        if (an < 0.01f || an > 100.0f) goto skip_acc;  /* |a| ≈ 0 或超大 */
        float anx = ax * an, any = ay * an, anz = az * an;
        float gnorm = 1.0f / an;

        /* 根据比力偏离重力的程度, 平滑降权: 偏离越大 → 信任越低 */
        float dev = gnorm - GRAVITY_MSS;
        float trust = 1.0f;
        {
            float adev = dev > 0.0f ? dev : -dev;  /* |a| - g */
            if (adev > 0.5f) {
                trust = 0.5f / adev;               /* 远离 1g: 信任 ~ 1/adev */
                if (trust < 0.05f) trust = 0.05f;  /* 地板: 不完全关死 */
            }
        }

        /* 将信任度注入 R: R_eff = R / trust, 相当于放大测量噪声 */
        float r_scale = 1.0f / trust;

        /* H: ∂h/∂q — 预测重力对四元数的 Jacobi (3×6, 后两列为 0) */
        mat_t H; mat_init(&H, 3, 6, f->H);
        memset(f->H, 0, sizeof(f->H));
        H.data[0 * 6 + 0] = -2.0f * q2;  H.data[0 * 6 + 1] =  2.0f * q3;
        H.data[0 * 6 + 2] = -2.0f * q0;  H.data[0 * 6 + 3] =  2.0f * q1;
        H.data[1 * 6 + 0] =  2.0f * q1;  H.data[1 * 6 + 1] =  2.0f * q0;
        H.data[1 * 6 + 2] =  2.0f * q3;  H.data[1 * 6 + 3] =  2.0f * q2;
        H.data[2 * 6 + 0] =  2.0f * q0;  H.data[2 * 6 + 1] = -2.0f * q1;
        H.data[2 * 6 + 2] = -2.0f * q2;  H.data[2 * 6 + 3] =  2.0f * q3;

        /* 预测重力方向 */
        float h0 = 2.0f * (q1*q3 - q0*q2);
        float h1 = 2.0f * (q0*q1 + q2*q3);
        float h2 = q0*q0 - q1*q1 - q2*q2 + q3*q3;

        /* 新息 z = acc - h(q) */
        float y0 = anx - h0, y1 = any - h1, y2 = anz - h2;

        /* ── 方向门控: |y| > 阈值 → 水平加速度污染, 跳过修正 ── */
        /*         计时恢复: 连续触发 > 500ms 强制放行, 防四元数死锁  */
        {
            float rk = y0*y0 + y1*y1 + y2*y2;
            f->innov_norm = sqrtf(rk);

            if (rk > f->acc_dir_thresh * f->acc_dir_thresh) {
                f->gate_cnt++;
                if (f->gate_cnt <= 500) {
                    f->gate_trig = 1;
                    goto skip_acc;
                }
                /* 500~600ms: 强制放行, gate_trig 仍报 1(可观测) 但允许修正 */
                if (f->gate_cnt >= 600) f->gate_cnt = 0;
            } else {
                f->gate_cnt = 0;
            }
        }

        /* S = H·P·H' + R·r_scale */
        mat_t HT;  mat_init(&HT,  6, 3, f->tmp6x3);
        mat_t PHt; mat_init(&PHt, 6, 3, f->tmp3x6);
        mat_t S;   mat_init(&S,  3, 3, f->tmp3x3);

        mat_trans(&H, &HT);
        mat_mul(&P, &HT, &PHt);           /* PHt = P·H' (6×3) */
        mat_mul(&H, &PHt, &S);            /* S = H·P·H' (3×3) */
        /* + R·r_scale 直接加对角线 */
        S.data[0] += f->R_diag[0] * r_scale;
        S.data[4] += f->R_diag[1] * r_scale;
        S.data[8] += f->R_diag[2] * r_scale;

        /* K = P·H'·inv(S) */
        mat_t Sinv; mat_init(&Sinv, 3, 3, f->S_inv);
        mat_t K; mat_init(&K, 6, 3, f->K);
        if (mat_inv(&S, &Sinv) == 0) {
            mat_mul(&PHt, &Sinv, &K);

            /* 新息过大时降增益(防野值) */
            float rk = y0*y0 + y1*y1 + y2*y2;
            float scale = 1.0f;
            if (rk > 0.1f) scale = 0.1f / rk;
            if (scale < 0.01f) scale = 0.01f;

            /* x = x + K·y — 更新四元数和零偏 */
            float dx[6];
            dx[0] = scale * (K.data[0*3+0]*y0 + K.data[0*3+1]*y1 + K.data[0*3+2]*y2);
            dx[1] = scale * (K.data[1*3+0]*y0 + K.data[1*3+1]*y1 + K.data[1*3+2]*y2);
            dx[2] = scale * (K.data[2*3+0]*y0 + K.data[2*3+1]*y1 + K.data[2*3+2]*y2);
            dx[3] = scale * (K.data[3*3+0]*y0 + K.data[3*3+1]*y1 + K.data[3*3+2]*y2);
            dx[4] = scale * (K.data[4*3+0]*y0 + K.data[4*3+1]*y1 + K.data[4*3+2]*y2);
            dx[5] = scale * (K.data[5*3+0]*y0 + K.data[5*3+1]*y1 + K.data[5*3+2]*y2);

            q0 += dx[0];  q1 += dx[1];  q2 += dx[2];  q3 += dx[3];
            bx  += dx[4];  by += dx[5];

            /* 四元数归一化 */
            float inv = rsqrt(q0*q0 + q1*q1 + q2*q2 + q3*q3);
            q0 *= inv;  q1 *= inv;  q2 *= inv;  q3 *= inv;

            /* P = P - K·H·P */
            {
                mat_t HP; mat_init(&HP, 3, 6, f->tmp6x3);
                mat_mul(&H, &P, &HP);        /* HP = H*P (3×6) */
                mat_t KHP; mat_init(&KHP, 6, 6, f->tmp6x6);
                mat_mul(&K, &HP, &KHP);      /* KHP = K*HP (6×6) */
                mat_sub(&P, &KHP, &P);       /* P = P - KHP */
            }
        }
    }
    skip_acc: ;

    /* ── 6. 限幅 ── */
    {
        float lim = 0.01f * dt;
        if (bx >  lim) bx =  lim;  if (bx < -lim) bx = -lim;
        if (by >  lim) by =  lim;  if (by < -lim) by = -lim;

        /* P 下界: 防方差坍缩至零 → 增益消失 */
        if (f->P[4*6+4] < 1e-8f) f->P[4*6+4] = 1e-8f;
        if (f->P[5*6+5] < 1e-8f) f->P[5*6+5] = 1e-8f;

        /* P 上界: 防长期无修正时膨胀 → 恢复时 K 过大踹飞四元数 */
        for (int i = 0; i < 4; i++) {
            if (f->P[i*6+i] > 0.25f) f->P[i*6+i] = 0.25f;  /* σ_q ≤ 0.5 ≈ 28° */
        }
        if (f->P[4*6+4] > 0.01f)  f->P[4*6+4] = 0.01f;    /* σ_b ≤ 0.1 rad/s */
        if (f->P[5*6+5] > 0.01f)  f->P[5*6+5] = 0.01f;
    }

    /* ── 7. 写回 ── */
    f->q[0] = q0;  f->q[1] = q1;  f->q[2] = q2;  f->q[3] = q3;
    f->bias[0] = bx;  f->bias[1] = by;
}
