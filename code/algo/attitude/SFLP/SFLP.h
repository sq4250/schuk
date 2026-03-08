#ifndef _ATTITUDE_SFLP_H
#define _ATTITUDE_SFLP_H

#include "attitude.h"
#include "zf_common_typedef.h"
#include "imu.h"

// SFLP (Sensor Fusion Low Power) 姿态解算
// 利用 IMU660RC (LSM6DSV16X) 硬件四元数直出，跳过软件融合
// 仅适用于 IMU660RC

void SFLP_init(void);
void SFLP_update(imu_data_t imu_data);
float SFLP_get_roll(void);
float SFLP_get_pitch(void);
float SFLP_get_yaw(void);

const attitude_ops_t* SFLP_get_ops(void);

#endif
