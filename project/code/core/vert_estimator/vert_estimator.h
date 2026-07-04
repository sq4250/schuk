#pragma once

#include "hal/imu/hal_imu.h"

void  vert_estimator_init(float noise_vel, float noise_bias, float noise_tof);
void  vert_estimator_reset(void);
void  vert_estimator_tick(const imu_data_t *imu);
float vert_estimator_velocity(void);
float vert_estimator_position(void);
float vert_estimator_bias(void);
float vert_estimator_tof_raw_cm(void);
uint8 vert_estimator_tof_n_inl(void);
float vert_estimator_f_z_g(void);
