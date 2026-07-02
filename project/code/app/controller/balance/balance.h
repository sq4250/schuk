#pragma once
#include "zf_common_typedef.h"
#include "hal/imu/hal_imu.h"
#include "pid.h"
#include "filter.h"

void  bal_init(void);
void  bal_sync_params(void);
void  bal_loop(const imu_data_t *imu);
void  bal_reset(void);
float bal_pitch(void);
float bal_roll(void);
void  bal_set(float pitch_angle, float roll_angle);
void  bal_freeze(void);
void  bal_thaw(void);
