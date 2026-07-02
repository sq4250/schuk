#pragma once

#include "zf_common_typedef.h"

#define TOF_ZONES 16

/* ── 原始 zone 数据: HAL 不做任何处理, 纯传递 ── */
typedef struct {
    int16  dist_mm[TOF_ZONES];   /* 传感器系原始距离 (mm) */
    uint8  status[TOF_ZONES];    /* target_status: 5/9=有效 */
    uint32 seq;                   /* 帧序号 */
    uint8  fresh;                 /* 本次读取是否为新帧 */
} tof_data_t;

#ifdef __cplusplus
extern "C" {
#endif

extern volatile uint8 tof_poll_req;

void       hal_tof_init(void);
void       hal_tof_callback(void);
void       hal_tof_read(tof_data_t *out);

#ifdef __cplusplus
}
#endif
