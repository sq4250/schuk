#include "car_comm.h"
#include "hal/uart/hal_uart.h"
#include <string.h>

/* ═══════════════════════════════════════════════════════
 *  帧常量
 * ═══════════════════════════════════════════════════════ */
#define FRM_HDR0  0xAA
#define FRM_HDR1  0x55

/* 车→飞机: CMD 0x20 STATUS (20B payload: a_fwd, a_lat, wx, wy, theta) */
#define FRM_CMD_STATUS  0x20
#define FRM_STATUS_LEN  20
#define FRM_STATUS_SIZE (4 + FRM_STATUS_LEN + 1)   /* 25 */

/* 飞机→车 */
#define FRM_CMD_ACCEL   0x10
#define FRM_ACCEL_LEN   8
#define FRM_ACCEL_SIZE  (4 + FRM_ACCEL_LEN + 1)    /* 13 */

#define FRM_CMD_WP      0x30
#define FRM_WP_LEN      48                        /* 6路点 × 8B */
#define FRM_WP_SIZE     (4 + FRM_WP_LEN + 1)      /* 53 */

#define FRM_CMD_START   0x31
#define FRM_START_LEN   0
#define FRM_START_SIZE  (4 + FRM_START_LEN + 1)    /* 5 */

/* ═══════════════════════════════════════════════════════
 *  接收: CMD 0x20 STATUS (车→飞机)
 * ═══════════════════════════════════════════════════════ */

static volatile car_state_t s_car;
static uint8  s_buf[FRM_STATUS_SIZE];
static uint8  s_len;

void car_feed(uint8 byte) {
    /* 调试: 每 50 字节打印一次确认 ISR 在工作 */
    static uint16 raw_n;
    if (++raw_n == 1 || raw_n >= 50) {
        if (raw_n >= 50) raw_n = 0;
        printf("[CAR_RX] byte=%02X len=%u\n", byte, s_len);
    }

    if (s_len < FRM_STATUS_SIZE) {
        s_buf[s_len++] = byte;
    } else {
        memmove(s_buf, s_buf + 1, FRM_STATUS_SIZE - 1);
        s_buf[FRM_STATUS_SIZE - 1] = byte;
    }
    if (s_len < FRM_STATUS_SIZE) return;

    /* 调试: 有 25 字节就打印帧头 */
    static uint8 dbg_cnt;
    if (++dbg_cnt >= 20) { dbg_cnt = 0;
        printf("[FRM] %02X %02X %02X %02X XOR=%02X\n",
               s_buf[0], s_buf[1], s_buf[2], s_buf[3], s_buf[24]);
    }

    if (s_buf[0] != FRM_HDR0 || s_buf[1] != FRM_HDR1) return;
    if (s_buf[2] != FRM_CMD_STATUS || s_buf[3] != FRM_STATUS_LEN) return;

    /* XOR 校验 */
    uint8 x = 0;
    for (int j = 0; j < 2 + FRM_STATUS_LEN; j++) x ^= s_buf[2 + j];
    if (x != s_buf[FRM_STATUS_SIZE - 1]) return;

    memcpy((void *)&s_car.a_fwd,   &s_buf[4],  4);
    memcpy((void *)&s_car.a_lat,   &s_buf[8],  4);
    memcpy((void *)&s_car.world_x, &s_buf[12], 4);
    memcpy((void *)&s_car.world_y, &s_buf[16], 4);
    memcpy((void *)&s_car.theta,   &s_buf[20], 4);
    s_car.seq++;
    printf("[CAR] theta=%.1fdeg x=%.0f y=%.0f\n",
           s_car.theta * (180.0f / 3.14159265f), s_car.world_x, s_car.world_y);
}

void car_init(void) {
    memset((void *)&s_car, 0, sizeof(s_car));
    s_len = 0;
    uart_cb_add(UART_CH_CAR, car_feed);
}

car_state_t car_get(void) {
    car_state_t out;
    uint32 s1, s2;
    do {
        s1  = s_car.seq;
        out = s_car;
        s2  = s_car.seq;
    } while (s1 != s2);
    return out;
}

/* ═══════════════════════════════════════════════════════
 *  发送: 飞机→车
 * ═══════════════════════════════════════════════════════ */

/* ── CMD 0x10: 世界加速度 [m/s²] ── */
void car_send_cmd_accel(float a_n, float a_w) {
    uint8 buf[FRM_ACCEL_SIZE];
    buf[0] = FRM_HDR0;
    buf[1] = FRM_HDR1;
    buf[2] = FRM_CMD_ACCEL;
    buf[3] = FRM_ACCEL_LEN;
    memcpy(&buf[4], &a_n, sizeof(float));
    memcpy(&buf[8], &a_w, sizeof(float));

    uint8 x = 0;
    for (int j = 0; j < 2 + FRM_ACCEL_LEN; j++) x ^= buf[2 + j];
    buf[FRM_ACCEL_SIZE - 1] = x;

    uart_write(UART_CH_CAR, buf, FRM_ACCEL_SIZE);
}

/* ── CMD 0x30: n 个 slot_id (u8×n), n≤6 ── */
void car_send_cmd_wp(const uint8 *slot_ids, uint8 n) {
    if (n > 6) n = 6;
    uint8 buf[11];  /* 4 + 6 + 1 */
    buf[0] = FRM_HDR0; buf[1] = FRM_HDR1;
    buf[2] = FRM_CMD_WP; buf[3] = n;

    for (uint8 i = 0; i < n; i++) buf[4 + i] = slot_ids[i];

    uint8 x = 0;
    for (uint8 j = 0; j < 2 + n; j++) x ^= buf[2 + j];
    buf[4 + n] = x;

    printf("[WP] %u lit:", (unsigned)n);
    for (uint8 i = 0; i < n; i++) printf(" %u", (unsigned)slot_ids[i]);
    printf("\r\n");

    uart_write(UART_CH_CAR, buf, (uint16)(5 + n));
}

/* ── CMD 0x31: 启动信号 ── */
void car_send_cmd_start(void) {
    uint8 buf[FRM_START_SIZE];
    buf[0] = FRM_HDR0;
    buf[1] = FRM_HDR1;
    buf[2] = FRM_CMD_START;
    buf[3] = FRM_START_LEN;

    /* XOR: CMD ^ LEN */
    buf[FRM_START_SIZE - 1] = buf[2] ^ buf[3];

    uart_write(UART_CH_CAR, buf, FRM_START_SIZE);
}

/* ── CMD 0x32: 停止+复位 ── */
void car_send_cmd_stop(void) {
    uint8 buf[5];    /* AA 55 | 0x32 | 0 | XOR */
    buf[0] = FRM_HDR0;
    buf[1] = FRM_HDR1;
    buf[2] = 0x32;
    buf[3] = 0;
    buf[4] = 0x32;   /* CMD ^ LEN = 0x32 ^ 0 */
    uart_write(UART_CH_CAR, buf, 5);
}
