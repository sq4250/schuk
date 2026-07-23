#pragma once

#include "hal/imu/hal_imu.h"

void  vvel_init(float noise_vel, float noise_bias, float noise_tof);
void  vvel_reset(void);
void  vvel_tick(const imu_data_t *imu);
float vvel_velocity(void);
float vvel_position(void);
float vvel_bias(void);
float vvel_tof_raw_cm(void);
uint8 vvel_tof_n_inl(void);
float vvel_f_z_g(void);
