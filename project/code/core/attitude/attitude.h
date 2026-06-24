#pragma once

#include "zf_common_typedef.h"

typedef struct {
    float roll, pitch, yaw;
    float q[4];
} attitude_t;

#ifdef __cplusplus
extern "C" {
#endif

void        attitude_init(void);
void        attitude_update(void);
attitude_t *attitude_get(void);

#ifdef __cplusplus
}
#endif
