#pragma once

#include "types.h"

/* ═══════════════════════════════════════════════════════════════
 *  目标点管理器 (2D 固定点 + 微漂 KF + GNN 匹配)
 *
 *  输入: world 系 circle 位置 (cm), 每帧一批
 *  内部: 每个目标独立 KF [north, west], birth/death 管理
 *  输出: 带 ID 的跟踪目标列表
 * ═══════════════════════════════════════════════════════════════ */

void tracker_init(void);

/* 喂入一帧 world 系 detections (已去重, 已 ground→world) */
void tracker_update(const vec2f_t *det, uint8 n);

/* 查询 */
uint8 tracker_count(void);
bool  tracker_get(uint8 idx, vec2f_t *pos, uint8 *id);
