#pragma once
#include "../types.h"
#include "hal/imgb/hal_imgb.h"

/* ═══════════════════════════════════════════════════════════════
 *  perception_frame_t — V形纯几何投影输出 (无状态, 无滤波)
 *
 *  职责: V形像素坐标 + 姿态 + 高度 → 机体地面坐标 (cm)
 *  信标匹配不再由此层处理, 由 beacon_manager 做 world→pixel 匹配
 * ═══════════════════════════════════════════════════════════════ */

typedef struct {
    /* ── V 标记检测 (像素→地面投影, 保留原样) ── */
    bool  v_found;
    float v_confidence;          /* 0~1 */
    float v_fwd_cm;              /* V中心 机体前向 (cm)          */
    float v_left_cm;             /* V中心 机体左向 (cm)          */
    float v_dir_fwd;             /* V方向 单位向量 (前分量)      */
    float v_dir_left;            /* V方向 单位向量 (左分量)      */

    /* ── circles 的 ground 位置 (机体前/左 cm, 相对飞机) ── */
    uint8  c_count;
    float  c_fwd_cm[IMG_MAX_CIRCLES];
    float  c_left_cm[IMG_MAX_CIRCLES];

    /* ── 原始视线 (供光流旋转补偿用) ── */
    float crx, cry;              /* V中心 cam系视线方向          */

    /* ── 帧元数据 ── */
    uint8  channel;              /* 0=IMGB_CH_A, 1=IMGB_CH_B   */
    uint16 age_ms;               /* 距上帧毫秒 (供差分速度)     */
} perception_frame_t;
