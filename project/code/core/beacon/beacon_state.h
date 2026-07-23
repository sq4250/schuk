#pragma once
#include "zf_common_typedef.h"
#include <stdbool.h>

/* beacon_state — 信标跨核共享. task_vis 写入, task_car 读取. 全 cm. */

#define BK_MAX     8
#define BK_SLOT_NONE  255

typedef enum { BK_ST_UNVISITED = 0, BK_ST_LIT = 1 } bk_state_enum;

typedef struct {
    float  world_n, world_w;
    uint8  slot_id;
    uint8  state;
    bool   in_view;
    bool   explored;
    float  matched_n, matched_w;
    bool   hidden;
} bk_entry_t;

typedef struct {
    uint8  beacon_count;
    bk_entry_t beacons[BK_MAX];
    volatile uint32 stamp;
} bk_shared_t;

extern bk_shared_t g_bk;

void bk_state_init(void);
