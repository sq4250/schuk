#pragma once

#include "zf_common_typedef.h"
#include "core/image/image.h"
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

/* 图像板 → MCU */
#define IMG_CMD_PONG   0x60
#define IMG_CMD_RESULT 0x61
#define IMG_CMD_ERROR  0x62

#define IMG_RESULT_HEADER  15
#define IMG_CIRCLE_SZ      4
#define IMG_RESULT_TAIL    1
#define IMG_MAX_CIRCLES    8
#define IMG_RESULT_MAX_PAY (IMG_RESULT_HEADER + IMG_MAX_CIRCLES * IMG_CIRCLE_SZ + IMG_RESULT_TAIL)
#define IMG_RX_BUF          128

#define IMGB_CH_A  0
#define IMGB_CH_B  1

/* ── API ── */

void imgb_init(uint8 ch, uart_index_enum idx, uint32 baud,
               uart_tx_pin_enum tx, uart_rx_pin_enum rx);
bool imgb_poll(uint8 ch, detection_result_t *out);
bool imgb_online(uint8 ch);
void imgb_start(uint8 ch);
void imgb_stop(uint8 ch);
