#include "world_estimator.h"
#include "config.h"
#include "utils/phys_const.h"
#include "core/linalg/linalg.h"
#include "core/image/projection.h"
#include "core/filter/filter.h"
#include <math.h>
#include <string.h>

/* ═══════════════════════════════════════════════════════════════
 *  2 路独立 3 态 Kalman filter: [pos(cm), vel(cm/s), bias(cm/s²)]
 *
 *  连续模型:
 *    ṗ = v
 *    v̇ = a_meas − bias + w_v       (a_meas = IMU world水平加速度)
 *    ḃ = w_b                        (bias 随机游走)
 *
 *  离散 (dt):
 *    p += v·dt + ½(a_meas − bias)·dt²
 *    v += (a_meas − bias)·dt
 *    bias 不变
 *
 *  F = [1  dt  −½dt²]     G = [½dt²]     H = [1, 0, 0]
 *      [0  1   −dt  ]         [ dt  ]
 *      [0  0    1   ]         [ 0   ]
 * ═══════════════════════════════════════════════════════════════ */

#define KF_Q_ACC   100.0f    /* 加速度过程噪声 (cm²/s³), 参照vert_est */
#define KF_Q_BIAS  0.1f      /* 偏置随机游走 (cm²/s⁴) */
#define KF_P0_POS  40000.0f  /* 初始位置方差 (σ=200cm, 冷启动未知位置) */
#define KF_P0_VEL  400.0f    /* 初始速度方差 (σ=20cm/s) */
#define KF_P0_BIAS 25.0f     /* 初始偏置方差 (σ=5cm/s²) */
#define KF_P_MIN   1e-3f     /* 协方差下限 */
#define KF_CHI2_99  9.210f   /* χ²(2) 99% 门限, 野值剔除 */
#define KF_ACC_SCALE (GRAVITY_MSS * 100.0f) /* g → cm/s² (979.36) */

typedef struct {
    float p, v, b;
    float p00, p01, p02, p11, p12, p22;
} kf3_t;

static kf3_t s_n, s_w;
static drone_world_state_t s_car;
static float s_a_north, s_a_west;     /* 滤波后世界水平加速度 (cm/s²) */
static float s_a_fwd, s_a_left;       /* 机体系水平加速度 (cm/s²) */
static filter_bw2_t s_bw2_north, s_bw2_west;
static float s_yaw;                   /* 最近帧 yaw (rad) */
static uint8 s_startup;
static bool s_car_ok;

void world_est_init(void) {
    memset(&s_n, 0, sizeof(s_n));
    memset(&s_w, 0, sizeof(s_w));
    s_n.p00 = s_w.p00 = KF_P0_POS;
    s_n.p11 = s_w.p11 = KF_P0_VEL;
    s_n.p22 = s_w.p22 = KF_P0_BIAS;
    s_startup = 5;
    filter_bw2_init(&s_bw2_north, 1000.0f, WORLD_EST_ACC_BW2_FC);
    filter_bw2_init(&s_bw2_west,  1000.0f, WORLD_EST_ACC_BW2_FC);
    s_car_ok = false;
}

/* ── 单路 predict: pos/vel 由 a_meas−bias 驱动 ── */
static void kf3_predict(kf3_t *k, float a_meas, float dt) {
    float dt2 = dt * dt;
    float h   = 0.5f * dt2;          /* ½dt² */
    float az  = a_meas - k->b;       /* 真加速度 = 量测 − 偏置估计 */

    /* 状态预测 */
    k->p += k->v * dt + az * h;
    k->v += az * dt;

    /* P = F·P·Fᵀ + Q,   F = [1, dt, -h; 0, 1, -dt; 0, 0, 1]
     * M = F·P:  row₀=[a0,a1,a2], row₁=[_,b1,b2], row₂=[0,0,1]·P */
    float p00 = k->p00, p01 = k->p01, p02 = k->p02;
    float p11 = k->p11, p12 = k->p12, p22 = k->p22;

    float a0 = p00 + dt * p01 - h * p02;
    float a1 = p01 + dt * p11 - h * p12;
    float a2 = p02 + dt * p12 - h * p22;
    float b1 = p11 - dt * p12;
    float b2 = p12 - dt * p22;

    float qv = KF_Q_ACC, qb = KF_Q_BIAS;
    /* P₀₀ = a0 + dt·a1 - h·a2 + Q₀₀ */
    k->p00 = a0 + dt * a1 - h * a2 + qv * dt2 * dt * 0.33333334f + qb * h * h;
    /* P₀₁ = a1 - dt·a2 + Q₀₁ (对称, P₁₀ 不单独算) */
    k->p01 = a1 - dt * a2 + qv * dt2 * 0.5f + qb * h * dt;
    /* P₀₂ = a2 + Q₀₂ */
    k->p02 = a2 - qb * h;
    /* P₁₁ = b1 - dt·b2 + Q₁₁ */
    k->p11 = b1 - dt * b2 + qv * dt + qb * dt2;
    /* P₁₂ = b2 + Q₁₂ (≈0, b2 含 -dt·p22) */
    k->p12 = b2;
    /* P₂₂ = P₂₂ + Q₂₂ (F 第三行=[0,0,1], 不旋转) */
    k->p22 = p22 + qb;
}

/* ── 单路 update (位置观测) ── */
static void kf3_update_pos(kf3_t *k, float y, float R) {
    float S  = k->p00 + R;
    float K0 = k->p00 / S;
    float K1 = k->p01 / S;
    float K2 = k->p02 / S;

    k->p += K0 * y;
    k->v += K1 * y;
    k->b += K2 * y;

    float p00 = k->p00, p01 = k->p01, p02 = k->p02;
    k->p00 = p00 - K0 * p00;
    k->p01 = p01 - K0 * p01;
    k->p02 = p02 - K0 * p02;
    k->p11 = k->p11 - K1 * p01;
    k->p12 = k->p12 - K1 * p02;
    k->p22 = k->p22 - K2 * p02;

    if (k->p00 < KF_P_MIN) k->p00 = KF_P_MIN;
    if (k->p11 < KF_P_MIN) k->p11 = KF_P_MIN;
}

void world_est_predict(float dt, const float q[4], const float acc[3], float yaw) {
    quat_t qq = { q[0], q[1], q[2], q[3] };
    float M[9];
    leveling_matrix_from_quat(M, &qq);          /* body → level */

    float a_lev[3];
    linalg_rot_apply(M, acc, a_lev);            /* acc 在 level 系 (g) */

    s_a_fwd  = a_lev[0] * KF_ACC_SCALE;  /* 机体系前向加速度 */
    s_a_left = a_lev[1] * KF_ACC_SCALE;  /* 机体系左向加速度 */

    float c = cosf(yaw), s = sinf(yaw);
    s_a_north = filter_bw2_calc(&s_bw2_north,
        (c * a_lev[0] - s * a_lev[1]) * KF_ACC_SCALE);
    s_a_west  = filter_bw2_calc(&s_bw2_west,
        (s * a_lev[0] + c * a_lev[1]) * KF_ACC_SCALE);

    s_yaw = yaw;

    kf3_predict(&s_n, s_a_north, dt);
    kf3_predict(&s_w, s_a_west,  dt);
}

void world_est_update_position(float north, float west, float R) {
    float yn = north - s_n.p, yw = west - s_w.p;

    /* TODO: χ² 门控暂时关闭, 调试期全部接受 */
    (void)s_startup;

    kf3_update_pos(&s_n, yn, R);
    kf3_update_pos(&s_w, yw, R);
}

/* ── 小车状态 ── */
void world_est_set_car(float wx, float wy, float ax, float ay) {
    s_car.world_n = wx; s_car.world_w = wy;
    s_car.world_an = ax; s_car.world_aw = ay;
    s_car_ok = true;
}

const drone_world_state_t *world_est_get_car(void) {
    return s_car_ok ? &s_car : NULL;
}

/* ── 飞机状态 ── */
const drone_world_state_t *world_est_get(void) {
    static drone_world_state_t d;
    d.world_n  = s_n.p; d.world_w  = s_w.p;
    d.world_vn = s_n.v; d.world_vw = s_w.v;
    d.world_an = s_n.b; d.world_aw = s_w.b;

    /* 世界 → 机身旋转 */
    float c = cosf(s_yaw), s_y = sinf(s_yaw);
    d.body_fwd  =  c * d.world_n + s_y * d.world_w;
    d.body_left = -s_y * d.world_n + c * d.world_w;
    d.body_vf   =  c * d.world_vn + s_y * d.world_vw;
    d.body_vl   = -s_y * d.world_vn + c * d.world_vw;

    return &d;
}

float world_est_acc_north(void) { return s_a_north; }
float world_est_acc_west(void)  { return s_a_west;  }
float world_est_acc_fwd(void)   { return s_a_fwd;   }
float world_est_acc_left(void)  { return s_a_left;  }
