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

/* attitude.h — core/iekf/iekf.h 已包含时提供 IEKF 指针, 否则用 void* */
#ifdef ATTITUDE_IEKF_ACCESS
#include "core/iekf/iekf.h"
#endif

void        attitude_init(void);
void        attitude_update(const imu_data_t *imu);
attitude_t *attitude_get(void);
float       attitude_get_acc_scale(void);

/* IEKF 指针 (供 task_perception 做观测更新) */
#ifdef ATTITUDE_IEKF_ACCESS
iekf_t     *attitude_get_iekf(void);
#else
void       *attitude_get_iekf_p(void);
#endif

#ifdef __cplusplus
}
#endif
