#pragma once

#include "zf_common_typedef.h"

/* ── 硬件配置 ── */
#define TOF_UART_NUM        UART_4
#define TOF_BAUDRATE        921600
#define TOF_TX_PIN          UART4_TX_P14_1
#define TOF_RX_PIN          UART4_RX_P14_0

/* ── 接收缓冲区 ── */
#define TOF_LIDAR_POINT_NUM 64
#define TOF_RX_BUF_SIZE     2048

/* ── 数据提取 ── */
#define TOF_CONFIDENCE_MIN  10
#define TOF_DISTANCE_SCALE  0.1f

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
