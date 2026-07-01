#pragma once
#include "zf_common_typedef.h"
#include "hal/imu/hal_imu.h"
#include "pid.h"
#include "filter.h"

void  trn_init(void);
void  trn_sync_params(void);
void  trn_loop(const imu_data_t *imu);
void  trn_reset(void);
float trn_out(void);
void  trn_set(float yaw_rate);
void  trn_freeze(void);
void  trn_thaw(void);
