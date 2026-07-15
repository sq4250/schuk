#pragma once
#include "types.h"

/* 车→飞机: 车回传世界位置 (CMD 0x20 接收) */
typedef struct {
    float  world_x, world_y;   /* 车世界位置 cm (NWU) */
    uint32 seq;
} car_state_t;

void        car_init(void);
void        car_feed(uint8 byte);
car_state_t car_get(void);

/* 飞机→车: 下发世界系速度指令 (CMD 0x10 发送)
   vn: 世界北向速度 [cm/s]
   vw: 世界西向速度 [cm/s] */
void car_send_cmd_vel(float vn, float vw);
