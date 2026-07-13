#pragma once

#include "types.h"

/* ═══════════════════════════════════════════════════════════════
 *  目标点管理器 (2D 固定点 + 微漂 KF + GNN 匹配)
 *
 *  输入: world 系 circle 位置 (cm), 每帧一批
 *  内部: 每个目标独立 KF [north, west], birth/death 管理
 *  输出: 槽号=ID (0~7), O(1) 查询
 * ═══════════════════════════════════════════════════════════════ */

void tracker_init(void);

/* 喂入一帧 world 系 detections */
void tracker_update(const vec2f_t *det, uint8 n);

/* O(1) 按 ID 查询, 返回是否活跃 */
bool  tracker_get(uint8 id, vec2f_t *pos);

/* 遍历所有活跃目标; idx=0..count()-1 */
uint8 tracker_count(void);
bool  tracker_nth(uint8 idx, vec2f_t *pos, uint8 *id);

/* CSV 调试: 打印目标列表 "id0,n0,w0,id1,n1,w1,..." (最多 4 个, 空=-1,0,0) */
void  tracker_print_csv(void);
