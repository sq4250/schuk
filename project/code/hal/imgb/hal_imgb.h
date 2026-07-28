#pragma once

#include "zf_common_typedef.h"
#include "types.h"
#include "hal/uart/hal_uart.h"

/* ═══════════════════════════════════════════════════════════════
 *  图像板 UART 协议 & HAL API
 *
 *  帧: AA 55 | CMD | LEN | PAYLOAD[LEN] | XOR
 * ═══════════════════════════════════════════════════════════════ */

#define IMG_HDR0  0xAA
#define IMG_HDR1  0x55

/* MCU → 图像板 */
#define IMG_CMD_PING   0x50
#define IMG_CMD_START  0x51
#define IMG_CMD_STOP   0x52
#define IMG_CMD_BEACON 0x53  /* 期望信标像素位置 */

/* 图像板 → MCU */
#define IMG_CMD_PONG   0x60
#define IMG_CMD_RESULT 0x61
#define IMG_CMD_ERROR  0x62

/*
 *  RESULT 帧 payload (像素坐标, CYT2 不再做 pixel→ray):
 *   [0]     v_found (uint8)
 *   [1-4]   v_confidence (float LE)
 *   [5-8]   v_center_px (float LE)
 *   [9-12]  v_center_py (float LE)
 *   [13-16] v_dir_px (float LE)
 *   [17-20] v_dir_py (float LE)
 *   [21-22] circle_count (uint16 LE)
 *   [23..]  circles: N× (px:int16 LE + py:int16 LE) = N×4B
 *   [tail]  label_overflow (uint8)
 */
#define IMG_RESULT_HEADER  23   /* v_found(1)+conf(4)+center(8)+dir(8)+count(2) */
#define IMG_CIRCLE_SZ      4    /* px(int16=2) + py(int16=2) */
#define IMG_RESULT_TAIL    1
#define IMG_MAX_CIRCLES    8
#define IMG_RESULT_MAX_PAY (IMG_RESULT_HEADER + IMG_MAX_CIRCLES * IMG_CIRCLE_SZ + IMG_RESULT_TAIL)
#define IMG_RX_BUF          128

#define IMGB_CH_A  0
#define IMGB_CH_B  1

/* ── 像素系检测结果 (CYT2 直传, CYT4 本地做 pixel→ray) ── */
typedef struct {
    bool      v_found;
    float     v_confidence;        /* V 识别置信度 (0~1, 综合圆度/长宽比/面积) */
    float     v_center_px, v_center_py;  /* V 中心像素坐标 */
    float     v_dir_px, v_dir_py;        /* V 方向像素向量 */
    vec2i16_t circles[IMG_MAX_CIRCLES];  /* 圆形目标像素坐标 */
    uint16    circle_count;
    bool      label_overflow;
} vision_pixel_t;

/* ── API ── */

void imgb_init(uint8 ch, uart_index_enum idx, uint32 baud,
               uart_tx_pin_enum tx, uart_rx_pin_enum rx);
bool imgb_poll(uint8 ch, vision_pixel_t *out);
bool imgb_online(uint8 ch);
void imgb_start(uint8 ch);
void imgb_stop(uint8 ch);

/* 发送期望信标像素位置到图像板叠加显示 (测试用)
 *   proj: 绝对像素坐标数组 (int16)
 *   n:    信标数量 (≤ IMG_MAX_CIRCLES) */
void imgb_send_beacon_px(uint8 ch, const vec2i16_t *proj, uint8 n);
