#pragma once
#include "zf_common_typedef.h"
#include "hal/imu/hal_imu.h"
#include "pid.h"
#include "filter.h"

void  hgt_init(void);
void  hgt_sync_params(void);
void  hgt_loop(const imu_data_t *imu);
void  hgt_reset(void);
float hgt_out(void);
void  hgt_set(float target_height);
float hgt_get(void);
void  hgt_freeze(void);
void  hgt_thaw(void);
