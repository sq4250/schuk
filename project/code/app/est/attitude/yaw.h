#pragma once
#include "zf_common_typedef.h"
#include "hal/imu/hal_imu.h"

/* yaw — 2 态 Kalman [yaw_rad, bias_rad_s]. 由 attitude 聚合调用. */

void  yaw_est_init(void);
void  yaw_est_predict(const imu_data_t *imu);
void  yaw_est_correct(float yaw_obs_rad);
float yaw_est_get(void);
