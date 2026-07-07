#pragma once

#include "imu_driver.h"

typedef struct {
    float gyro_x, gyro_y, gyro_z;    /* rad/s */
    float accel_x, accel_y, accel_z; /* g */
    uint8 ok;
} imu_data_t;

#ifdef __cplusplus
extern "C" {
#endif

void       hal_imu_init(imu_model_t model);
void       hal_imu_sync(void);
uint8      hal_imu_ok(void);
uint8      hal_imu_has_quat(void);
imu_data_t hal_imu_read(void);
uint8      hal_imu_read_quat(quat_t *q);

#ifdef __cplusplus
}
#endif
