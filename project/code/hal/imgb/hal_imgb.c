#include "hal_imgb.h"
#include "zf_driver_delay.h"
#include <string.h>

#define IMGB_PING_RETRY_MS   50
#define IMGB_PING_TIMEOUT_MS 500

/* ═══════════════════════════════════════════════════════════════
 *  每通道状态
 * ═══════════════════════════════════════════════════════════════ */

typedef struct {
    uint8  uart_ch;
    uint8  rx[IMG_RX_BUF], pos, state, need;
    vision_pixel_t det;
    uint32 seq;
    bool   fresh, online;
    bool   pong_recv;      /* 上次查询后是否收到过 PONG */
} imgb_ch_t;

static imgb_ch_t s_ch[2];

/* ═══════════════════════════════════════════════════════════════
 *  帧发送
 * ═══════════════════════════════════════════════════════════════ */

static void send_frame(uint8 uart_ch, uint8 cmd, const uint8 *pay, uint8 len) {
    uint8 buf[IMG_RX_BUF];
    buf[0] = IMG_HDR0; buf[1] = IMG_HDR1; buf[2] = cmd; buf[3] = len;
    if (len && pay) memcpy(&buf[4], pay, len);
    uint8 x = 0;
    for (uint8 i = 0; i < (uint8)(2 + len); i++) x ^= buf[2 + i];
    buf[4 + len] = x;
    uart_write(uart_ch, buf, (uint16)(5 + len));
}

/* ═══════════════════════════════════════════════════════════════
 *  RESULT 解码
 * ═══════════════════════════════════════════════════════════════ */

static bool decode_result(const uint8 *pay, uint8 len, vision_pixel_t *out) {
    if (len < IMG_RESULT_HEADER) return false;
    memset(out, 0, sizeof(*out));
    out->v_found = (bool)pay[0];
    memcpy(&out->v_confidence,  &pay[1],  4);
    memcpy(&out->v_center_px,   &pay[5],  4);
    memcpy(&out->v_center_py,   &pay[9],  4);
    memcpy(&out->v_dir_px,      &pay[13], 4);
    memcpy(&out->v_dir_py,      &pay[17], 4);
    uint16 n = (uint16)(pay[21] | (pay[22] << 8));
    if (n > IMG_MAX_CIRCLES) n = IMG_MAX_CIRCLES;
    uint8 p = IMG_RESULT_HEADER;
    for (uint16 i = 0; i < n && p + IMG_CIRCLE_SZ <= len; i++) {
        memcpy(&out->circles[i].x, &pay[p],     2);
        memcpy(&out->circles[i].y, &pay[p + 2], 2);
        p += IMG_CIRCLE_SZ;
        out->circle_count++;
    }
    if (p < len) out->label_overflow = (bool)pay[p];
    return true;
}

/* ═══════════════════════════════════════════════════════════════
 *  帧解析
 * ═══════════════════════════════════════════════════════════════ */

static void feed(imgb_ch_t *c, uint8 byte) {
    switch (c->state) {
    case 0:
        if (byte == IMG_HDR0) { c->rx[0] = byte; c->pos = 1; c->state = 1; }
        break;
    case 1:
        if (byte == IMG_HDR1)      { c->rx[1] = byte; c->pos = 2; c->state = 2; }
        else if (byte == IMG_HDR0) { c->rx[0] = byte; c->pos = 1; }
        else                       { c->state = 0; }
        break;
    case 2:
        c->rx[c->pos++] = byte;
        if (c->pos == 4) {
            c->need = 5 + c->rx[3];
            if (c->need > IMG_RX_BUF) { c->state = 0; break; }
        }
        if (c->pos >= 4 && c->pos == c->need) {
            uint8 x = 0;
            for (uint8 i = 0; i < (uint8)(2 + c->rx[3]); i++) x ^= c->rx[2 + i];
            if (x == c->rx[c->need - 1]) {
                uint8 cmd = c->rx[2], len = c->rx[3], *pay = &c->rx[4];
                switch (cmd) {
                case IMG_CMD_PONG:
                    c->online    = true;
                    c->pong_recv = true;
                    break;
                case IMG_CMD_RESULT: {
                    vision_pixel_t d;
                    if (decode_result(pay, len, &d)) {
                        uint32 s = c->seq + 1;
                        c->det = d; c->seq = s; c->fresh = true;
                    }
                    break;
                }
                }
            }
            c->state = 0;
        }
        break;
    }
}

static void feed_A(uint8 b) { feed(&s_ch[0], b); }
static void feed_B(uint8 b) { feed(&s_ch[1], b); }

/* ═══════════════════════════════════════════════════════════════
 *  API
 * ═══════════════════════════════════════════════════════════════ */

void imgb_init(uint8 ch, uart_index_enum idx, uint32 baud,
               uart_tx_pin_enum tx, uart_rx_pin_enum rx) {
    if (ch > 1) return;

    imgb_ch_t *c = &s_ch[ch];
    memset(c, 0, sizeof(*c));
    c->uart_ch = (ch == 0) ? UART_CH_IMGA : UART_CH_IMGB;
    uart_init_ch(c->uart_ch, idx, baud, tx, rx);
    uart_cb_add(c->uart_ch, ch == 0 ? feed_A : feed_B);

    /* PING 握手: 重试直到 CYT2 响应或超时 */
    for (int i = 0; i < (int)(IMGB_PING_TIMEOUT_MS / IMGB_PING_RETRY_MS); i++) {
        send_frame(c->uart_ch, IMG_CMD_PING, NULL, 0);
        system_delay_ms(IMGB_PING_RETRY_MS);
        if (c->online) break;
    }
}

bool imgb_poll(uint8 ch, vision_pixel_t *out) {
    if (ch > 1 || !out) return false;
    imgb_ch_t *c = &s_ch[ch];
    if (!c->fresh) return false;

    vision_pixel_t tmp;
    uint32 s1, s2;
    do { s1 = c->seq; tmp = c->det; s2 = c->seq; } while (s1 != s2);
    *out = tmp;
    c->fresh = false;
    return true;
}

bool imgb_online(uint8 ch) {
    if (ch > 1) return false;
    send_frame(s_ch[ch].uart_ch, IMG_CMD_PING, NULL, 0);
    bool ok = s_ch[ch].pong_recv;
    s_ch[ch].pong_recv = false;
    return ok;
}

void imgb_start(uint8 ch) { if (ch <= 1) send_frame(s_ch[ch].uart_ch, IMG_CMD_START, NULL, 0); }
void imgb_stop(uint8 ch)  { if (ch <= 1) send_frame(s_ch[ch].uart_ch, IMG_CMD_STOP,  NULL, 0); }

/* ═══════════════════════════════════════════════════════════════
 *  测试: 发送期望信标像素到图像板叠加显示
 * ═══════════════════════════════════════════════════════════════ */

void imgb_send_beacon_px(uint8 ch, const vec2i16_t *proj, uint8 n) {
    if (ch > 1 || !proj || n == 0) return;
    if (n > IMG_MAX_CIRCLES) n = IMG_MAX_CIRCLES;

    /* 打包: N × (int16 px_abs, int16 py_abs) */
    uint8 pay[IMG_RX_BUF];
    uint8 p = 0;
    for (uint8 i = 0; i < n && p + 4 <= IMG_RX_BUF; i++) {
        memcpy(&pay[p],     &proj[i].x, 2); p += 2;
        memcpy(&pay[p],     &proj[i].y, 2); p += 2;
    }
    send_frame(s_ch[ch].uart_ch, IMG_CMD_BEACON, pay, p);
}
