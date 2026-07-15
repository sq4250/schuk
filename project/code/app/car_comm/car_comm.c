#include "car_comm.h"
#include "hal/uart/hal_uart.h"
#include <string.h>

/* 车→飞机 帧: AA 55 | cmd(0x20) | len(8) | world_x world_y (2×f32, 世界位置 cm) | xor */
#define FRM_HDR0  0xAA
#define FRM_HDR1  0x55
#define FRM_CMD   0x20
#define FRM_LEN   8
#define FRM_SIZE  13

/* 飞机→车 速度指令 帧: AA 55 | cmd(0x10) | len(8) | vn(f32) vw(f32) | xor
   vn: 世界北向速度 [cm/s], vw: 世界西向速度 [cm/s] */
#define FRM_CMD_VEL  0x10
#define FRM_VEL_LEN  8
#define FRM_VEL_SIZE 13

static volatile car_state_t s_car;   /* ISR ⇄ 主循环共享 */

static uint8  s_buf[FRM_SIZE];
static uint8  s_len;

/* ── UART ISR 逐字节送入, 滑动窗口解析 ── */
void car_feed(uint8 byte) {
    if (s_len < FRM_SIZE) {
        s_buf[s_len++] = byte;
    } else {
        memmove(s_buf, s_buf + 1, FRM_SIZE - 1);
        s_buf[FRM_SIZE - 1] = byte;
    }
    if (s_len < FRM_SIZE) return;

    if (s_buf[0] != FRM_HDR0 || s_buf[1] != FRM_HDR1) return;
    if (s_buf[2] != FRM_CMD  || s_buf[3] != FRM_LEN)  return;

    /* XOR 校验 */
    uint8 x = 0;
    for (int j = 0; j < 2 + FRM_LEN; j++) x ^= s_buf[2 + j];
    if (x != s_buf[FRM_SIZE - 1]) return;

    memcpy((void *)&s_car.world_x, &s_buf[4], 4);
    memcpy((void *)&s_car.world_y, &s_buf[8], 4);
    s_car.seq++;
}

void car_init(void) {
    memset((void *)&s_car, 0, sizeof(s_car));
    s_len = 0;
    uart_cb_add(UART_CH_CAR, car_feed);
}

/* ── 无锁一致性读: seq 前后一致才返回 ── */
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

/* ── 飞机→车: 下发世界系速度指令 (CMD 0x10) ── */
void car_send_cmd_vel(float vn, float vw) {
    uint8 buf[FRM_VEL_SIZE];
    buf[0] = FRM_HDR0;
    buf[1] = FRM_HDR1;
    buf[2] = FRM_CMD_VEL;
    buf[3] = FRM_VEL_LEN;
    memcpy(&buf[4], &vn, sizeof(float));
    memcpy(&buf[8], &vw, sizeof(float));

    /* XOR 校验: CMD + LEN + PAYLOAD */
    uint8 x = 0;
    for (int j = 0; j < 2 + FRM_VEL_LEN; j++) x ^= buf[2 + j];
    buf[FRM_VEL_SIZE - 1] = x;

    uart_write(UART_CH_CAR, buf, FRM_VEL_SIZE);
}
