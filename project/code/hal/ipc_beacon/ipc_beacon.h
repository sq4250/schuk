#pragma once

#include "zf_common_typedef.h"
#include <stdbool.h>

/* ═══════════════════════════════════════════════════════════════
 *  IPC Beacon — M7_0 → M7_1 信标状态 + 车位置共享
 *
 *  共享内存 + seqlock + cache 管理, 参照 ipc_vision.c
 *  M7_0: 写 (task_aux 50Hz)
 *  M7_1: 读 (car_master_update 20Hz)
 * ═══════════════════════════════════════════════════════════════ */

#define IPC_BEACON_MAX 8
#define BEACON_SLOT_NONE  255
#define SEARCH_SLOT_ID    254       /* 探索点特殊ID, 见 config.h */

typedef enum {
    BK_STATE_UNVISITED = 0,
    BK_STATE_LIT       = 1,
} ipc_beacon_state_t;

/* ── 单个信标条目 ── */
typedef struct {
    float   world_n, world_w;    /* 世界坐标 (m, NWU) — 统一米制 */
    uint8   slot_id;             /* 槽位号 0..BEACON_COUNT-1 */
    uint8   state;               /* 0=UNVISITED, 1=LIT */
    bool    in_view;             /* 本帧在摄像头视野内 (matched) */
    uint8   _pad;
    float   body_dist;           /* 飞机→信标 body 距离 (m) */
} ipc_beacon_entry_t;

/* ── 共享内存整体 ── */
typedef struct {
    uint32 seq;                    /* seqlock: 奇数=写中, 偶数=完成 */

    /* ── 信标列表 ── */
    uint8  beacon_count;
    ipc_beacon_entry_t beacons[IPC_BEACON_MAX];

    /* ── 当前选中 ── */
    uint8  selected_slot;          /* 255=无 */
    float  target_body_fwd;        /* body 系目标 (m, 前向) */
    float  target_body_left;       /* body 系目标 (m, 左向) */

    /* ── 搜索回退 ── */
    bool   search_valid;
    float  search_world_n;         /* 簇搜索中心 (m, NWU) */
    float  search_world_w;

    /* ── 车位置 (M7_0 从 UART2 RX 获取, 转给 M7_1) ── */
    float  car_world_n;            /* 车世界位置 (m) */
    float  car_world_w;

    /* ── 时间戳 ── */
    uint32 timestamp;              /* 递增, 供读者检测更新 */
} ipc_beacon_t;

/* ── 双核通用 ── */
void ipc_beacon_init(void);

/* ── M7_0: 写 ── */
void ipc_beacon_write(const ipc_beacon_t *data);

/* ── M7_1: 读, 返回 true 表示有新数据 ── */
bool ipc_beacon_read(ipc_beacon_t *out, uint32 *last_timestamp);
