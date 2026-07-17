#pragma once
#include "types.h"

typedef struct {
    float roll, pitch, yaw_rate;
    float throttle;
    bool  armed, patrol, telem_en;
    bool  wp_patrol;    /* 巡点模式: CMD 0x3E/0x3F */
} gcs_cmd_t;

/*
 * ═══════════════════════════════════════════════════════════════
 *  可调参数 ID (黄金源) — 上位机 / MCU 参数索引的唯一真相来源
 * ═══════════════════════════════════════════════════════════════
 *
 * 增删参数必须同步以下文件, 缺一不可:
 *   1. 本 enum                   ← 你正在改的
 *   2. gcs_comm.c  s_default[]   ← 默认值数组, 按索引逐一对齐
 *   3. 运行: python scripts/gen_param_ids.py   ← 重新生成 TS 常量
 *   4. 运行: python scripts/gen_param_ids.py --cross-check
 *      如报 MISMATCH, 修正 upper/src/data/params.ts 中对应的 id
 *
 * 每组注释标注了参数个数, 用于核对索引对齐.
 * GCS_PARAM_COUNT 自动等于最后一组末尾 + 1.
 */
enum {
    /* 平衡-角速度环 6 */    PID_BAL_GYRO_BW2_FC=0, PID_BAL_GYRO_D_ERR_BW2_FC, PID_BAL_GYRO_KP, PID_BAL_GYRO_KI, PID_BAL_GYRO_KD, PID_BAL_GYRO_PERIOD,
    /* 平衡-角度环 6 */      PID_BAL_ANGLE_D_BW2_FC,  PID_BAL_ANGLE_KP, PID_BAL_ANGLE_KI, PID_BAL_ANGLE_KD, PID_BAL_ANGLE_PERIOD, PID_BAL_ANG_REF_BW2_FC,
    /* 平衡-速度环 P 8 */    PID_BAL_SPEED_BW2_FC,    PID_BAL_SPEED_D_ERR_BW2_FC, PID_BAL_SPEED_KP, PID_BAL_SPEED_KI, PID_BAL_SPEED_KD, PID_BAL_SPEED_PERIOD, PID_BAL_SPEED_LIMIT, PID_BAL_SPEED_I_LIMIT,
    /* 平衡-位置环 P 6 */    PID_BAL_POS_P_BW2_FC, PID_BAL_POS_P_D_BW2_FC, PID_BAL_POS_P_KP, PID_BAL_POS_P_KI, PID_BAL_POS_P_KD, PID_BAL_POS_P_PERIOD,
    /* 平衡-位置环 R 6 */    PID_BAL_POS_R_BW2_FC, PID_BAL_POS_R_D_BW2_FC, PID_BAL_POS_R_KP, PID_BAL_POS_R_KI, PID_BAL_POS_R_KD, PID_BAL_POS_R_PERIOD,
    /* 高度-高度环 6 */      PID_HGT_HEIGHT_BW2_FC,   PID_HGT_HEIGHT_D_BW2_FC, PID_HGT_HEIGHT_KP, PID_HGT_HEIGHT_KI, PID_HGT_HEIGHT_KD, PID_HGT_HEIGHT_PERIOD,
    /* 高度-速度环 6 */      PID_HGT_VEL_BW2_FC,      PID_HGT_VEL_D_BW2_FC, PID_HGT_VEL_KP, PID_HGT_VEL_KI, PID_HGT_VEL_KD, PID_HGT_VEL_PERIOD,
    /* 转向-角度环 5 */      PID_TURN_ANGLE_D_BW2_FC, PID_TURN_ANGLE_KP, PID_TURN_ANGLE_KI, PID_TURN_ANGLE_KD, PID_TURN_ANGLE_PERIOD,
    /* 转向-角速度环 6 */    PID_TURN_GYRO_BW2_FC,    PID_TURN_GYRO_D_ERR_BW2_FC, PID_TURN_GYRO_KP, PID_TURN_GYRO_KI, PID_TURN_GYRO_KD, PID_TURN_GYRO_PERIOD,
    /* 悬停 1 */             PID_HOVER_DUTY,
    /* IMU 3 */              PID_IMU_MOUNT_ROLL_DEG,   PID_IMU_MOUNT_PITCH_DEG, PID_IMU_MOUNT_YAW_DEG,
    /* 航向 2 */             PID_YAW_P,                PID_BEARING_FILT_ALPHA,
    /* 目标 1 */             PID_TARGET_HEIGHT,
    /* TD 滤波 3 */        PID_TD_R, PID_TD_H0, PID_TD_EMA,
    /* 相机安装 2 */       PID_CAM_A_ALPHA, PID_CAM_B_ALPHA,
    /* 限幅 3 */           PID_BAL_POS_SPD_LIMIT,    /* 位置→速度 (°/s), 0=不限 */
                           PID_BAL_ANG_RATE_LIMIT,   /* 角度→角速度 (°/s), 0=不限 */
                           PID_BAL_RATE_DUTY_LIMIT,  /* 角速度→占空比 (0~1), 0=不限 */
    /* 轨迹规划 6 */       PID_TRAJ_V_MAX,           /* 最大速度 (cm/s) */
                           PID_TRAJ_A_MAX,           /* 加速度 (cm/s²) */
                           PID_TRAJ_TARGET_N,        /* 目标北 (cm, world NWU) */
                           PID_TRAJ_TARGET_W,        /* 目标西 (cm, world NWU) */
                           PID_TRAJ_KFF,             /* 速度前馈系数 (0~2) */
                           PID_TRAJ_KFF_ACC,         /* 加速度前馈系数 (0~2) */
    /* TD 速度估计 4 */    PID_AB_TD_R_FWD,          /* TD 前向 r (cm/s²) */
                           PID_AB_TD_H0_FWD,         /* TD 前向 h0 (s) */
                           PID_AB_TD_R_LEFT,         /* TD 侧向 r (cm/s²) */
                           PID_AB_TD_H0_LEFT,        /* TD 侧向 h0 (s) */
    /* 速度环 R 8 */       PID_BAL_SPEED_R_BW2_FC,   /* roll速度 Bw2 fc */
                           PID_BAL_SPEED_R_D_ERR_BW2_FC,
                           PID_BAL_SPEED_R_KP, PID_BAL_SPEED_R_KI, PID_BAL_SPEED_R_KD,
                           PID_BAL_SPEED_R_PERIOD, PID_BAL_SPEED_R_LIMIT, PID_BAL_SPEED_R_I_LIMIT,
    GCS_PARAM_COUNT
};

extern volatile float gcs_param[GCS_PARAM_COUNT];
extern volatile uint8 gcs_param_dirty;

void      gcs_init(void);
void      gcs_feed(uint8 byte);
gcs_cmd_t gcs_get_cmd(void);
void      gcs_send(float roll, float pitch, float yaw, float height);
void      gcs_send_tof(float tof_cm, float vel, float pos, float fz);
void      gcs_send_att(float roll, float pitch, float yaw, float ax, float ay, float az, float gx, float gy, float gz);
void      gcs_send_imgb(uint8 online_a, uint8 online_b);
void      gcs_send_vel(float vn, float vw);

/* ── 环使能位掩码 (16b, 0=禁用 1=启用, 默认全开) ── */
#define LOOP_BAL_RATE       0x0001
#define LOOP_BAL_ANG        0x0002
#define LOOP_BAL_SPD_PITCH  0x0004   /* 速度环 pitch */
#define LOOP_BAL_SPD_ROLL   0x0200   /* 速度环 roll */
#define LOOP_BAL_SPD        (LOOP_BAL_SPD_PITCH | LOOP_BAL_SPD_ROLL)
#define LOOP_BAL_POS_PITCH  0x0008   /* 位置环 pitch */
#define LOOP_BAL_POS_ROLL   0x0010   /* 位置环 roll */
#define LOOP_BAL_POS        (LOOP_BAL_POS_PITCH | LOOP_BAL_POS_ROLL)
#define LOOP_HGT_HGT       0x0020
#define LOOP_HGT_VEL       0x0040
#define LOOP_TRN_ANG       0x0080
#define LOOP_TRN_RATE      0x0100
#define LOOP_FF            0x0400   /* 前馈: 速度前馈 + 加速度前馈 */

extern volatile uint16 gcs_loop_enable;
extern volatile uint8  gcs_rc_enable;    /* 遥控开关: 0=关(默认), 1=开 */
