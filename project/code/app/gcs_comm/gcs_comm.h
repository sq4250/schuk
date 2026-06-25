#pragma once

#include "types.h"

typedef struct {
    float roll, pitch, yaw_rate;
    float throttle;
    bool  armed;
    bool  patrol;
    bool  telem_en;
} gcs_cmd_t;

/* 可调参数 ID — 按控制环分组, FS = 1000/period 自动算 */
enum {
    /* 平衡-角速度环 6 */
    PID_BAL_GYRO_BW2_FC = 0,
    PID_BAL_GYRO_D_ERR_BW2_FC,
    PID_BAL_GYRO_KP,
    PID_BAL_GYRO_KI,
    PID_BAL_GYRO_KD,
    PID_BAL_GYRO_PERIOD,
    /* 平衡-角度环 5 */
    PID_BAL_ANGLE_D_BW2_FC,
    PID_BAL_ANGLE_KP,
    PID_BAL_ANGLE_KI,
    PID_BAL_ANGLE_KD,
    PID_BAL_ANGLE_PERIOD,
    /* 平衡-速度环 6 */
    PID_BAL_SPEED_BW2_FC,
    PID_BAL_SPEED_D_ERR_BW2_FC,
    PID_BAL_SPEED_KP,
    PID_BAL_SPEED_KI,
    PID_BAL_SPEED_KD,
    PID_BAL_SPEED_PERIOD,
    /* 平衡-位置环 5 */
    PID_BAL_POS_D_BW2_FC,
    PID_BAL_POS_KP,
    PID_BAL_POS_KI,
    PID_BAL_POS_KD,
    PID_BAL_POS_PERIOD,
    /* 高度-高度环 6 */
    PID_HGT_HEIGHT_BW2_FC,
    PID_HGT_HEIGHT_D_BW2_FC,
    PID_HGT_HEIGHT_KP,
    PID_HGT_HEIGHT_KI,
    PID_HGT_HEIGHT_KD,
    PID_HGT_HEIGHT_PERIOD,
    /* 高度-速度环 6 */
    PID_HGT_VEL_BW2_FC,
    PID_HGT_VEL_D_BW2_FC,
    PID_HGT_VEL_KP,
    PID_HGT_VEL_KI,
    PID_HGT_VEL_KD,
    PID_HGT_VEL_PERIOD,
    /* 转向-角度环 5 */
    PID_TURN_ANGLE_D_BW2_FC,
    PID_TURN_ANGLE_KP,
    PID_TURN_ANGLE_KI,
    PID_TURN_ANGLE_KD,
    PID_TURN_ANGLE_PERIOD,
    /* 转向-角速度环 6 */
    PID_TURN_GYRO_BW2_FC,
    PID_TURN_GYRO_D_ERR_BW2_FC,
    PID_TURN_GYRO_KP,
    PID_TURN_GYRO_KI,
    PID_TURN_GYRO_KD,
    PID_TURN_GYRO_PERIOD,
    /* 相机 7 */
    PID_CAM_K_DEG_PER_PIX = 45,
    PID_CAM_CX,
    PID_CAM_CY,
    PID_V_DIR_PX_STEP,
    PID_CAM_MOUNT_PITCH_DEG,
    PID_CAM_MOUNT_ROLL_DEG,
    PID_CAM_MOUNT_YAW_DEG,
    /* IMU 安装 3 */
    PID_IMU_MOUNT_ROLL_DEG,
    PID_IMU_MOUNT_PITCH_DEG,
    PID_IMU_MOUNT_YAW_DEG,
    /* 目标跟踪 5 */
    PID_TRACKER_MAX_POINTS,
    PID_TRACKER_MATCH_DIST,
    PID_TRACKER_KEEP_ALIVE_LONG,
    PID_TRACKER_KEEP_ALIVE_FAST,
    PID_TRACKER_REACH_DIST,
    /* 航向估计 2 */
    PID_YAW_P,
    PID_BEARING_FILT_ALPHA,
    /* 视觉滤波 4 */
    PID_VISION_DT,
    PID_VISION_BW2_FC,
    PID_VISION_AB_ALPHA,
    PID_VISION_AB_BETA,

    GCS_PARAM_COUNT
};

extern float gcs_param[GCS_PARAM_COUNT];

void      gcs_comm_init(void);
void      gcs_comm_feed(uint8 byte);
gcs_cmd_t gcs_comm_get_cmd(void);
void      gcs_comm_send_telem(float roll, float pitch, float yaw, float height);
