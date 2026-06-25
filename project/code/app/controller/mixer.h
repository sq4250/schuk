#pragma once
#include "zf_common_typedef.h"
#include "hal/imu/hal_imu.h"

void mix_init(void);
void mix_loop(const imu_data_t *imu);
void mix_hover(float duty);
