#pragma once

#include "zf_common_typedef.h"

/* ═══════════════════════════════════════════════════════════════
 *  vision_pipeline — Core 1 视觉管线
 *
 *  mt9v03x → 二值化 → 检测 → IPC 发像素坐标 → Core 0
 *  不做投影, 只发原始检测结果.
 * ═══════════════════════════════════════════════════════════════ */

void vision_pipeline_init(void);
void vision_pipeline_run(void);
