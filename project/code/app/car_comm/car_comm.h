#pragma once
#include "types.h"

typedef struct {
    float  ax, ay;       /* 车机体系加速度 cm/s² */
    uint32 seq;
} car_state_t;

void        car_init(void);
void        car_feed(uint8 byte);
car_state_t car_get(void);
