#pragma once

#include "hal/imu/hal_imu.h"

void  vert_estimator_init(float noise_vel, float noise_bias, float noise_tof,
                          uint16 period_accel, uint16 period_tof);
void  vert_estimator_tick(void);
float vert_estimator_velocity(void);
float vert_estimator_position(void);
