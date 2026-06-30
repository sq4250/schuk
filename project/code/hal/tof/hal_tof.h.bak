#pragma once

#include "zf_common_typedef.h"

typedef struct {
    float  height;
    uint32 seq;
    uint8  fresh;
} tof_data_t;

#ifdef __cplusplus
extern "C" {
#endif

void       hal_tof_init(void);
void       hal_tof_callback(void);
tof_data_t hal_tof_read(void);

#ifdef __cplusplus
}
#endif
