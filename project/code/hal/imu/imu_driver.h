#pragma once

#include "zf_common_typedef.h"
#include "types.h"

typedef struct {
    uint8 (*init)(float *acc_scale, float *gyro_scale);
    void  (*read)(int16 g[3], int16 a[3]);
    void  (*quat)(quat_t *q);
} imu_driver_t;

typedef enum { IMU_660RA, IMU_660RB, IMU_660RC, IMU_660RC_SFLP } imu_model_t;

const imu_driver_t *imu_660ra_get(void);
const imu_driver_t *imu_660rb_get(void);
const imu_driver_t *imu_660rc_get(void);
const imu_driver_t *imu_660rc_sflp_get(void);

static inline const imu_driver_t *imu_get(imu_model_t m) {
    switch (m) {
    case IMU_660RA:      return imu_660ra_get();
    case IMU_660RB:      return imu_660rb_get();
    case IMU_660RC:      return imu_660rc_get();
    case IMU_660RC_SFLP: return imu_660rc_sflp_get();
    }
    return NULL;
}
