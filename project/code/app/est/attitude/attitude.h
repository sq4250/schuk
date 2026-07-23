#pragma once
#include "zf_common_typedef.h"
#include "hal/imu/hal_imu.h"

/* attitude — 3D 姿态聚合. roll/pitch=Mahony, yaw=yaw.c (2态KF). 全 rad. */

typedef struct {
    float roll_rad, pitch_rad;
    float yaw_rad;           /* 世界 NWU 北零顺时 */
    float yaw_rel_rad;       /* 飞机−小车         */
    float q[4];
} attitude_t;

void        attitude_init(void);
void        attitude_update(const imu_data_t *imu);
void        attitude_yaw_predict(const imu_data_t *imu);
void        attitude_yaw_correct(float yaw_obs_rad);
float       attitude_yaw_get_rad(void);

attitude_t *attitude_get(void);
void        attitude_get_gyro_bias(float *bx, float *by, float *bz);  /* deg/s */
