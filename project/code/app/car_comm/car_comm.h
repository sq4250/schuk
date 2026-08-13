#pragma once
#include "types.h"

/* 车→飞机: 车回传状态 (CMD 0x20 接收, LEN=20) */
typedef struct {
    float  a_fwd, a_lat; /* 车身系加速度 [m/s²] (fwd, left) */
    float  world_x;      /* 小车INS世界位置 cm (NWU) */
    float  world_y;
    float  theta;        /* 小车INS航向 [rad] (共同世界系) */
    uint32 seq;
} car_state_t;

void        car_init(void);
void        car_feed(uint8 byte);
car_state_t car_get(void);

/* 飞机→车 下发 */

/* CMD 0x10: 世界加速度指令 [m/s²] */
void car_send_cmd_accel(float a_n, float a_w);

/* CMD 0x30: 下发 LIT 信标 slot_id (最多 6 个) */
void car_send_cmd_wp(const uint8 *slot_ids, uint8 n);

/* CMD 0x40: 下发多个目标相对小车的方向距离 (dist_cm[], bearing_rad[], n) */
void car_send_cmd_rel(const float *dist_cm, const float *bearing_rad, uint8 n);

/* CMD 0x31: 启动信号 */
void car_send_cmd_start(void);

/* CMD 0x32: 停止+复位 */
void car_send_cmd_stop(void);
