#pragma once
#include "../types.h"

/* ═══════════════════════════════════════════════════════════════
 *  perception_frame_t — 纯几何投影输出 (无状态, 无滤波)
 *
 *  职责: 像素坐标 + 姿态 + 高度 → 机体地面坐标 (cm)
 *  不做任何滤波/跟踪/匹配, 那是下游估计器的事
 * ═══════════════════════════════════════════════════════════════ */

#define PERC_MAX_CIRCLES  8

typedef struct {
    /* ── V 标记检测 ── */
    bool  v_found;
    float v_confidence;          /* 0~1 */
    float v_fwd_cm;              /* V中心 机体前向 (cm)          */
    float v_left_cm;             /* V中心 机体左向 (cm)          */
    float v_dir_fwd;             /* V方向 单位向量 (前分量)      */
    float v_dir_left;            /* V方向 单位向量 (左分量)      */

    /* ── 原始视线 (供光流旋转补偿用) ── */
    float crx, cry;              /* V中心 cam系视线方向          */

    /* ── 圆形检测 ── */
    uint8   circle_count;
    vec2f_t circles[PERC_MAX_CIRCLES];  /* 机体地面坐标 (fwd, left, cm) */

    /* ── 帧元数据 ── */
    uint8  channel;              /* 0=IMGB_CH_A, 1=IMGB_CH_B   */
    uint16 age_ms;               /* 距上帧毫秒 (供差分速度)     */
} perception_frame_t;
