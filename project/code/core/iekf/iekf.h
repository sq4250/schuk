#pragma once

#include "zf_common_typedef.h"
#include "hal/tof/hal_tof.h"
#include "hal/imgb/hal_imgb.h"
#include "app/car_comm/car_comm.h"

/* ═══════════════════════════════════════════════════════════════
 *  紧耦合 IEKF 观测器
 *
 *  状态 (9D):  R(SO(3)) + v(3) + P(3)
 *  预测:      陀螺积分 + a_b.z·R[:,2] (推力纯 body-Z 先验)
 *  观测:      TOF 16区 + V视线(3) + V切向(3) + 侧向力(2,自适应)
 *
 *  单位:      cm, cm/s, cm/s²
 *  重力:      G_CMSS = GRAVITY_MSS * 100 ≈ 979.36 cm/s²
 * ═══════════════════════════════════════════════════════════════ */

#define IEKF_N          9
#define IEKF_OBS_MAX    24     /* 16 TOF + 3 u_b + 3 t_b + 2 lateral */

/* ── 预计算常量 ── */
#define G_CMSS  (GRAVITY_MSS * 100.0f)    /* 重力 cm/s² */
#define G_W     {0.0f, 0.0f, -G_CMSS}      /* 世界系重力向量 */

/* ── TOF 16 区 body 系出射方向 ── */
#define TOF_N_ZONES  16
#define TOF_FOV_DEG  43.0f                 /* 4×4 对角 FoV */
#define TOF_R_BODY_CACHE_SIZE  (TOF_N_ZONES * 3)

/* ── 过程噪声 (cm/s² 或 rad/s 单位) ── */
#define IEKF_Q_GYRO    1.0f                /* (rad/s)², gyro 过程噪声 */
#define IEKF_Q_ACC     100.0f              /* (cm/s²)², acc 过程噪声 */

/* ── 观测噪声 ── */
#define IEKF_R_TOF     (1.5f * 1.5f)       /* cm², TOF 单区 */
#define IEKF_R_U       (1e-2f * 1e-2f)     /* rad², V 视线方向噪声 */
#define IEKF_R_T       (5e-2f * 5e-2f)     /* rad², V 切向方向噪声 */
#define IEKF_R_LAT_S   (0.01f * 0.01f)     /* (cm/s²)², 侧向力 强约束 */
#define IEKF_R_LAT_L   1e6f                /* (cm/s²)², 侧向力 退化 */

/* ── 侧向力自适应阈值 ── */
#define LATERAL_ACC_THRESH   30.0f         /* cm/s², ~0.03g */
#define LATERAL_GYRO_THRESH  0.5f          /* rad/s */

/* ── χ² 检验 ── */
#define IEKF_CHI2_99_1DOF    6.635f        /* p=0.01, 1-DOF */

/* ── 协方差初始化 (静止粗对准后) ── */
#define IEKF_P0_ATT       (0.1f * 0.1f)    /* rad², σ≈5.7° */
#define IEKF_P0_VEL       400.0f           /* (cm/s)², σ≈20cm/s */
#define IEKF_P0_POS_XY    40000.0f         /* cm², σ≈200cm */
#define IEKF_P0_POS_Z     100.0f           /* cm², σ≈10cm */

/* ── 协方差限幅 ── */
#define IEKF_P_MIN        1e-8f
#define IEKF_P_MAX_ATT    0.25f            /* rad², σ≈0.5rad ≈ 28° */
#define IEKF_P_MAX_VEL    10000.0f         /* (cm/s)² */
#define IEKF_P_MAX_POS    1e6f             /* cm² */

/* ── 数值 ── */
#define IEKF_EPS          1e-20f
#define IEKF_CHOL_DAMP    1e-6f


/* ═══════════════════════════════════════════════════════════════
 *  数据类型
 * ═══════════════════════════════════════════════════════════════ */

typedef struct {
    float R[9];                           /* body→world 旋转矩阵 (行主序: R[row*3+col]) */
    float v[3];                           /* 世界系速度 (cm/s) */
    float P[3];                           /* 世界系位置 (cm) */
} iekf_nominal_t;

typedef struct {
    float Sigma[IEKF_N * IEKF_N];         /* 9×9 协方差 (行主序: [row*IEKF_N+col]) */
    float dt;                             /* 预测步长 (s) */
    float gyro_noise;                     /* (rad/s)² */
    float acc_noise;                      /* (cm/s²)² */
    float tof_raw_cm;                     /* 最新 TOF 原始平均 (cm), 调试用 */
    float f_z_g;                          /* 世界Z比力 (g 单位), 调试用 */
    uint32 frame;
    uint8  initialized;
} iekf_state_t;

/* 完整的 IEKF 对象 */
typedef struct {
    iekf_nominal_t x;
    iekf_state_t   s;
} iekf_t;

/* ── 状态访问器 (inline, 供控制器等消费方使用) ── */

static inline float iekf_height(const iekf_t *f)  { return f->x.P[2]; }
static inline float iekf_vel_z(const iekf_t *f)   { return f->x.v[2]; }
static inline float iekf_vel_n(const iekf_t *f)   { return f->x.v[0]; }
static inline float iekf_vel_w(const iekf_t *f)   { return f->x.v[1]; }
static inline float iekf_pos_n(const iekf_t *f)   { return f->x.P[0]; }
static inline float iekf_pos_w(const iekf_t *f)   { return f->x.P[1]; }
static inline float iekf_tof_raw(const iekf_t *f) { return f->s.tof_raw_cm; }
static inline float iekf_f_z_g(const iekf_t *f)   { return f->s.f_z_g; }

/* 观测构造器: 传感器块逐步填充, 最后送入 ie_kf_update */
typedef struct {
    float z[IEKF_OBS_MAX];                /* 测量值 */
    float h[IEKF_OBS_MAX];                /* 观测预测 */
    float H[IEKF_OBS_MAX * IEKF_N];       /* 雅可比 (行主序: [row*IEKF_N+col]) */
    float R_diag[IEKF_OBS_MAX];           /* 对角噪声 */
    uint8 n;                              /* 当前维度 */
} iekf_obs_t;


/* ═══════════════════════════════════════════════════════════════
 *  API
 * ═══════════════════════════════════════════════════════════════ */

/* 初始化 */
void iekf_init(iekf_t *f, float dt,
               float gyro_noise, float acc_noise,
               float roll0, float pitch0,
               float P0_z);

/* 预测步 (1kHz, 在 task_attitude 中调用) */
void ie_kf_predict(iekf_t *f,
                   float gx, float gy, float gz,
                   float ax, float ay, float az);

/* 观测构造器: 重置 */
void iekf_obs_init(iekf_obs_t *obs);

/* 传感器块: 逐个填充 obs */
void iekf_tof_block(iekf_obs_t *obs, iekf_t *f,
                    const tof_data_t *tof);

void iekf_vision_block(iekf_obs_t *obs, const iekf_t *f,
                       const vision_ray_t *vis_a,
                       const vision_ray_t *vis_b,
                       const float R_cam_body_a[9],
                       const float R_cam_body_b[9],
                       const car_state_t *car);

void iekf_lateral_block(iekf_obs_t *obs, const iekf_t *f,
                        float ax, float ay, float az,
                        float gyro_norm);

/* 统一更新 (有观测时调用) */
void ie_kf_update(iekf_t *f, const iekf_obs_t *obs);

/* 工具: R(行主序) → 四元数 (w,x,y,z) */
void iekf_rot_to_quat(const float R[9], float q[4]);

/* ═══════════════════════════════════════════════════════════════
 *  TOF 安装校准 (手动标定辅助)
 *
 *  原理: TOF 16 区测距 → 拟合地面平面 → 得到 body 系法向量 n_tof
 *        与 IMU 推导的 body 系重力方向 n_imu = [R[6],R[7],R[8]]ᵀ 对比
 *
 *  如果 TOF_MOUNT_YAW_DEG 正确:  tof_roll ≈ iekf_roll, tof_pitch ≈ iekf_pitch
 *  如果不一致:                  调整 TOF_MOUNT_YAW_DEG 直到两者对齐
 *
 *  注意: 必须有机体倾斜 (roll 或 pitch 非零), 否则 yaw 不可观测.
 * ═══════════════════════════════════════════════════════════════ */
typedef struct {
    float tof_roll_deg;       /* TOF 平面拟合 roll (°) */
    float tof_pitch_deg;      /* TOF 平面拟合 pitch (°) */
    float iekf_roll_deg;      /* IEKF/IMU roll (°) */
    float iekf_pitch_deg;     /* IEKF/IMU pitch (°) */
    float yaw_err_deg;        /* XY 平面内 TOF vs IMU 角差 (°) */
    float tilt_deg;           /* 当前机体倾斜幅度 (°), >5° 才有可观的 yaw */
    int   n_valid;            /* 用于拟合的有效 TOF 区数 */
    uint8 valid;              /* n_valid >= 4 且 tilt >= 3° */
} iekf_tof_cal_t;

void iekf_tof_calibrate(iekf_tof_cal_t *cal, const iekf_t *f, const tof_data_t *tof);
