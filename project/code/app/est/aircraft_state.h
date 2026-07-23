#pragma once
#include "../../types.h"

/* ═══════════════════════════════════════════════════════════════
 *  aircraft_state_t — 飞机状态 唯一真源
 *
 *  全项目统一单位: cm, cm/s, rad, deg
 *  写端: 各估计器 (attitude, vertical, velocity_td)
 *  读端: 控制器 (balance, height, turn) + 通信 (gcs, car)
 *
 *  每个字段由唯一 owner 负责写入, 在读端做 volatile 访问
 * ═══════════════════════════════════════════════════════════════ */

typedef struct {
    /* ── 姿态 (est/attitude 写入) ── */
    float q_w, q_x, q_y, q_z;  /* 四元数 body→world (NWU)      */
    float roll_rad;             /* roll 角 (rad)                 */
    float pitch_rad;            /* pitch 角 (rad)                */
    float yaw_rad;              /* 世界航向 (rad, NWU 北零顺时)  */
    float gyro_bias_x;          /* 陀螺零偏 (deg/s)              */
    float gyro_bias_y;
    float gyro_bias_z;

    /* ── 垂直 (est/vertical 写入) ── */
    float height_cm;            /* 对地高度 (cm)                 */
    float vz_cm_s;              /* 垂向速度 (cm/s, ↑为正)       */
    float vz_bias_cm_s2;        /* 垂向加速度偏置 (cm/s²)       */

    /* ── 机体水平速度 (est/velocity_td 写入) ── */
    float body_vf_cm_s;         /* 机体前向速度 (cm/s)          */
    float body_vl_cm_s;         /* 机体左向速度 (cm/s)          */

    /* ── 视觉位置 (nav/visual_fusion 写入) ── */
    float body_fwd_cm;          /* V中心 机体前向位置 (cm)      */
    float body_left_cm;         /* V中心 机体左向位置 (cm)      */
    float world_n_cm;           /* 飞机世界北位置 (cm)          */
    float world_w_cm;           /* 飞机世界西位置 (cm)          */

    /* ── 视觉航向观测 (nav/visual_fusion 写入) ── */
    float v_yaw_obs_rad;        /* V标观测航向 (rad)            */
    float v_alpha_rad;          /* V标在机体帧的角度 (rad)      */

    /* ── 元数据 ── */
    uint32 timestamp_ms;
    uint16 valid_mask;          /* 哪些字段本帧更新过           */
} aircraft_state_t;

/* ── valid_mask 位定义 ── */
#define AC_VALID_ATTITUDE   0x0001
#define AC_VALID_VERTICAL   0x0002
#define AC_VALID_VELOCITY   0x0004
#define AC_VALID_POSITION   0x0008
#define AC_VALID_YAW_OBS    0x0010

/* ── 全局单例 ── */
extern volatile aircraft_state_t g_ac;

void aircraft_state_init(void);
