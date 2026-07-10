#pragma once

#include "zf_common_typedef.h"
#include "hal/imu/hal_imu.h"

typedef struct {
    float roll, pitch, yaw;  /* deg */
    float q[4];              /* w,x,y,z, body→world (unit quaternion) */
} attitude_t;

#ifdef __cplusplus
extern "C" {
#endif

void        attitude_init(void);
void        attitude_update(const imu_data_t *imu);
attitude_t *attitude_get(void);
void        attitude_get_acc(float *ax, float *ay);
void        attitude_get_gyro_bias(float *bx, float *by, float *bz);  /* deg/s */

#ifdef __cplusplus
}
#endif
