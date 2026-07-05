#pragma once
#include "types.h"

typedef struct {
    float  pos_x, pos_y, ax, ay;   /* 世界 cm, cm/s² */
    float  yaw;                    /* 世界航向 rad (NWU, 北零顺时) */
    uint32 seq;
} car_state_t;

void        car_init(void);
void        car_feed(uint8 byte);
car_state_t car_get(void);
