#ifndef _HAL_IMU_DRIVER_H_
#define _HAL_IMU_DRIVER_H_

#include "zf_common_typedef.h"
#include "types.h"

/* IMU 芯片驱动接口 (vtable) */
typedef struct {
    uint8 (*init)(float *acc_scale, float *gyro_scale);
    void  (*read)(int16 g[3], int16 a[3]);
    void  (*quat)(quat_t *q);
} imu_driver_t;

/* ── 型号 ── */
typedef enum {
    IMU_660RA,
    IMU_660RB,
    IMU_660RC,
    IMU_660RC_SFLP,
} imu_model_t;

/* 驱动获取函数(在各 imu_*.c 中实现) */
const imu_driver_t *imu_660ra_get(void);
const imu_driver_t *imu_660rb_get(void);
const imu_driver_t *imu_660rc_get(void);
const imu_driver_t *imu_660rc_sflp_get(void);

/* 统一入口: 按枚举拿驱动 */
static inline const imu_driver_t *imu_get(imu_model_t m)
{
    switch (m) {
    case IMU_660RA:       return imu_660ra_get();
    case IMU_660RB:       return imu_660rb_get();
    case IMU_660RC:       return imu_660rc_get();
    case IMU_660RC_SFLP:  return imu_660rc_sflp_get();
    }
    return NULL;
}

#endif
