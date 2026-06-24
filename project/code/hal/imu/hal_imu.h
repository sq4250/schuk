#ifndef _HAL_IMU_H_
#define _HAL_IMU_H_

#include "imu_driver.h"

/* ── IMU 传感器数据 ── */
typedef struct {
    float gyro_x, gyro_y, gyro_z;    /* deg/s */
    float accel_x, accel_y, accel_z; /* m/s^2 */
    uint8  ok;
} imu_data_t;

#ifdef __cplusplus
extern "C" {
#endif

void       hal_imu_init(imu_model_t model);
uint8      hal_imu_ok(void);
uint8      hal_imu_has_quat(void);
imu_data_t hal_imu_read(void);
uint8      hal_imu_read_quat(quat_t *q);

#ifdef __cplusplus
}
#endif

#endif
