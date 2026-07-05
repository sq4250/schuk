#pragma once
#include "types.h"

typedef struct {
    float roll, pitch, yaw_rate;
    float throttle;
    bool  armed, patrol, telem_en;
    int8  test;     /* 测试类型, -1=无, 0=电机, ... */
} gcs_cmd_t;

/* 可调参数 ID — 按控制环分组 */
enum {
    /* 平衡-角速度环 6 */    PID_BAL_GYRO_BW2_FC=0, PID_BAL_GYRO_D_ERR_BW2_FC, PID_BAL_GYRO_KP, PID_BAL_GYRO_KI, PID_BAL_GYRO_KD, PID_BAL_GYRO_PERIOD,
    /* 平衡-角度环 5 */      PID_BAL_ANGLE_D_BW2_FC,  PID_BAL_ANGLE_KP, PID_BAL_ANGLE_KI, PID_BAL_ANGLE_KD, PID_BAL_ANGLE_PERIOD,
    /* 平衡-速度环 6 */      PID_BAL_SPEED_BW2_FC,    PID_BAL_SPEED_D_ERR_BW2_FC, PID_BAL_SPEED_KP, PID_BAL_SPEED_KI, PID_BAL_SPEED_KD, PID_BAL_SPEED_PERIOD,
    /* 平衡-位置环 5 */      PID_BAL_POS_D_BW2_FC,    PID_BAL_POS_KP, PID_BAL_POS_KI, PID_BAL_POS_KD, PID_BAL_POS_PERIOD,
    /* 高度-高度环 6 */      PID_HGT_HEIGHT_BW2_FC,   PID_HGT_HEIGHT_D_BW2_FC, PID_HGT_HEIGHT_KP, PID_HGT_HEIGHT_KI, PID_HGT_HEIGHT_KD, PID_HGT_HEIGHT_PERIOD,
    /* 高度-速度环 6 */      PID_HGT_VEL_BW2_FC,      PID_HGT_VEL_D_BW2_FC, PID_HGT_VEL_KP, PID_HGT_VEL_KI, PID_HGT_VEL_KD, PID_HGT_VEL_PERIOD,
    /* 转向-角度环 5 */      PID_TURN_ANGLE_D_BW2_FC, PID_TURN_ANGLE_KP, PID_TURN_ANGLE_KI, PID_TURN_ANGLE_KD, PID_TURN_ANGLE_PERIOD,
    /* 转向-角速度环 6 */    PID_TURN_GYRO_BW2_FC,    PID_TURN_GYRO_D_ERR_BW2_FC, PID_TURN_GYRO_KP, PID_TURN_GYRO_KI, PID_TURN_GYRO_KD, PID_TURN_GYRO_PERIOD,
    PID_HOVER_DUTY,
    GCS_PARAM_COUNT
};

extern volatile float gcs_param[GCS_PARAM_COUNT];
extern volatile uint8 gcs_param_dirty;

void      gcs_init(void);
void      gcs_feed(uint8 byte);
gcs_cmd_t gcs_get_cmd(void);
int8      gcs_get_test(void);   /* 读+清测试类型, -1=无 */
void      gcs_send(float roll, float pitch, float yaw, float height);
