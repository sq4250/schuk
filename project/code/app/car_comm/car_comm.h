#pragma once

#include "types.h"

typedef struct {
    float  pos_x, pos_y;   /* 世界位置 (cm, NWU) */
    float  ax, ay;         /* 机体加速度 (cm/s²) */
    uint32 seq;            /* 帧序号, 变即新数据 */
} car_state_t;

void        car_comm_init(void);
void        car_comm_feed(uint8 byte);   /* UART ISR 逐字节送入 */
car_state_t car_comm_get_car(void);      /* 无锁一致性读 */
