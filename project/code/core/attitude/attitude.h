#pragma once

#include "zf_common_typedef.h"
#include "hal/imu/hal_imu.h"

typedef struct {
    float roll, pitch, yaw;  /* rad */
    float q[4];              /* w,x,y,z, body→world */
} attitude_t;

#ifdef __cplusplus
extern "C" {
#endif

void        attitude_init(void);
void        attitude_update(const imu_data_t *imu);
attitude_t *attitude_get(void);
uint8       attitude_gate_trig(void);
float       attitude_innov_norm(void);

#ifdef __cplusplus
}
#endif
