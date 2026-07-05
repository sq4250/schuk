#include "car_comm.h"
#include "hal/uart/hal_uart.h"
#include <string.h>

/* 车机帧: AA 55 | cmd(0x20) | len(20) | pos_x pos_y ax ay yaw (5×f32) | xor */
#define FRM_HDR0  0xAA
#define FRM_HDR1  0x55
#define FRM_CMD   0x20
#define FRM_LEN   20
#define FRM_SIZE  25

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

    /* 解析: 四个 memcpy 之间不会被同优先级 ISR 打断,
       seq++ 在最后保证消费者读到完整帧                         */
    memcpy((void *)&s_car.pos_x, &s_buf[4],  4);
    memcpy((void *)&s_car.pos_y, &s_buf[8],  4);
    memcpy((void *)&s_car.ax,    &s_buf[12], 4);
    memcpy((void *)&s_car.ay,    &s_buf[16], 4);
    memcpy((void *)&s_car.yaw,   &s_buf[20], 4);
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
