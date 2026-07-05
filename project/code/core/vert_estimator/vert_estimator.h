#pragma once

#include "hal/imu/hal_imu.h"

void  vert_estimator_init(void);
void  vert_estimator_tick(void);
float vert_estimator_velocity(void);
float vert_estimator_position(void);
float vert_estimator_bias(void);
float vert_estimator_tof_raw_cm(void);
uint8 vert_estimator_tof_n_inl(void);
float vert_estimator_f_z_g(void);
