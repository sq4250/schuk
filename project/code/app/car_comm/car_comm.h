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

/* 飞机→车: 下发动作指令 (CMD 0x10 发送)
   a:     纵向加速度 [cm/s²]  ← ⚠️ 单位是 cm/s², 不是 m/s²!
          小车端 (refactor/pure-executor) 做 ×0.01 → m/s²
          飞机端 car_master 做 NN输出(m/s²) ×100 → cm/s² 再调用此函数
   omega: 前轮转角角速度 [rad/s] (SI, 无需转换) */
void car_send_cmd_action(float a, float omega);
