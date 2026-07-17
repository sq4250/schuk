/**
 * beacon_state.h — 单核信标共享状态
 *
 * beacon_mgr (1kHz ISR) 写入 state/visible/explored
 * waypoint_gen (20Hz ISR) 写入 passed, 读取全部
 * task_car (20Hz ISR) 写入 car_world
 * stamp 版本号同步读写
 */
#pragma once
#include "zf_common_typedef.h"
#include "core/car_state.h"
#include <stdbool.h>

#define BK_MAX     8
#define BK_SLOT_NONE  255

typedef enum { BK_ST_UNVISITED = 0, BK_ST_LIT = 1 } bk_state_enum;

typedef struct {
    float  world_n, world_w;   /* world NWU (m) */
    uint8  slot_id;
    uint8  state;              /* 0=UNVISITED, 1=LIT */
    bool   in_view;
    bool   passed;     /* waypoint_gen: 车已穿过, 永久授权灭灯 */
    bool   explored;   /* 探索过. 踩灭→全局复位. 探索时可见则标记 */
    bool   visible;    /* 本帧在可见范围内 (FOV∩距离) */
    float  body_dist;
} bk_entry_t;

typedef struct {
    uint8  beacon_count;
    bk_entry_t beacons[BK_MAX];

    float  car_world_n, car_world_w;  /* 车位置 (m) */

    volatile uint32 stamp;       /* 写端递增, 读端检测更新 */
} bk_shared_t;

/* ── 全局单例 (beacon_mgr ISR 写, task_car ISR 读) ── */
extern bk_shared_t g_bk;

void bk_state_init(void);
