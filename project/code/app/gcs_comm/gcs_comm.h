#pragma once
#include "types.h"

typedef struct {
    float roll, pitch, yaw_rate;
    float throttle;
    bool  armed, patrol, telem_en;
} gcs_cmd_t;

/* 可调参数 ID — 按控制环分组 */
enum {
    /* 平衡-角速度环 6 */    PID_BAL_GYRO_BW2_FC=0, PID_BAL_GYRO_D_ERR_BW2_FC, PID_BAL_GYRO_KP, PID_BAL_GYRO_KI, PID_BAL_GYRO_KD, PID_BAL_GYRO_PERIOD,
    /* 平衡-角度环 5 */      PID_BAL_ANGLE_D_BW2_FC,  PID_BAL_ANGLE_KP, PID_BAL_ANGLE_KI, PID_BAL_ANGLE_KD, PID_BAL_ANGLE_PERIOD,
    /* 平衡-速度环 7 */      PID_BAL_SPEED_BW2_FC,    PID_BAL_SPEED_D_ERR_BW2_FC, PID_BAL_SPEED_KP, PID_BAL_SPEED_KI, PID_BAL_SPEED_KD, PID_BAL_SPEED_PERIOD, PID_BAL_SPEED_LIMIT,
    /* 平衡-位置环 6 */      PID_BAL_POS_BW2_FC, PID_BAL_POS_D_BW2_FC, PID_BAL_POS_KP, PID_BAL_POS_KI, PID_BAL_POS_KD, PID_BAL_POS_PERIOD,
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

/* ── 环使能位掩码 (1B, 0=禁用 1=启用, 默认全开) ── */
#define LOOP_BAL_RATE   0x01
#define LOOP_BAL_ANG    0x02
#define LOOP_BAL_SPD    0x04
#define LOOP_BAL_POS    0x08
#define LOOP_HGT_HGT    0x10
#define LOOP_HGT_VEL    0x20
#define LOOP_TRN_ANG    0x40
#define LOOP_TRN_RATE   0x80

extern volatile uint8 gcs_loop_enable;
extern volatile uint8 gcs_rc_enable;    /* 遥控开关: 0=关(默认), 1=开 */
