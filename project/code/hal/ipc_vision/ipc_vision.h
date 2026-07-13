#pragma once

#include "zf_common_typedef.h"
#include "types.h"

/* ═══════════════════════════════════════════════════════════════
 *  IPC Vision — Core 1 → Core 0 共享内存通信
 *
 *  共享内存 + seqlock + cache 管理, 参照 schuker-pilot-adrc-ver
 *  Core 1: 写 DetectionResult → vision_share
 *  Core 0: 读 vision_share → VisionShare
 * ═══════════════════════════════════════════════════════════════ */

#define VISION_MAX_CIRCLES 8

typedef struct {
    int16 x, y;
} vision_point_t;

typedef struct {
    uint32 seq;
    uint32 timestamp;
    bool   v_found;
    float  v_center_px, v_center_py;
    float  v_dir_px, v_dir_py;
    uint16 circle_count;
    vision_point_t circles[VISION_MAX_CIRCLES];
} vision_share_t;

/* 两端都调 */
void vision_share_init(void);

/* Core 1: 写检测结果 */
void vision_share_write(const vision_share_t *det);

/* Core 0: 读检测结果, 返回 true 表示有新数据 */
bool vision_share_read(vision_share_t *out, uint32 *last_timestamp);
