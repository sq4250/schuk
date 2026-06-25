#include "hal_tof.h"
#include "config.h"
#include "zf_driver_uart.h"
#include "zf_driver_delay.h"
#include "zf_common_headfile.h"
#include <string.h>

/* ── 协议常量 ── */
#define TOF_PREAMBLE          0xAA
#define TOF_CMD_GET_DISTANCE  0x02
#define TOF_CMD_STOP          0x0F
#define TOF_CMD_ACK           0x10
#define TOF_PREAMBLE_COUNT    4
#define TOF_HEADER_SIZE       10

/* ── 帧解析状态机 ── */
typedef enum {
    S_WAIT_PREAMBLE = 0,
    S_PREAMBLE_COUNT,
    S_ADDR,
    S_CMD,
    S_OFFSET_LO,
    S_OFFSET_HI,
    S_LEN_LO,
    S_LEN_HI,
    S_PAYLOAD,
    S_CHECKSUM,
} tof_rx_state_t;

/* ── 点云数据 ── */
typedef struct {
    int16 distance;
    uint16 noise;
    uint32 peak;
    uint8  confidence;
    uint32 intg;
    int16 reftof;
} tof_raw_point_t;

typedef struct {
    tof_raw_point_t points[HW_TOF_POINT_NUM];
    uint32 timestamp;
} tof_frame_t;

/* ── 内部状态 ── */
static bool s_init;
static float  s_height;
static volatile uint32 s_seq;
static uint32  s_last_seq;       /* 追踪 fresh */

static uint8  s_rx_buf[HW_TOF_RX_BUF];
static int16 s_rx_idx;
static tof_rx_state_t s_state;
static uint8  s_preamble_cnt;
static uint8  s_cmd;
static uint16 s_data_len;
static tof_frame_t s_frame;

/* ── 复位解析器 ── */
static void reset_parser(void)
{
    s_state = S_WAIT_PREAMBLE;
    s_preamble_cnt = 0;
    s_rx_idx = 0;
    s_data_len = 0;
}

/* ── 校验和 ── */
static uint8 calc_checksum(uint8 sum_init, const uint8 *data, int32 len)
{
    uint8 sum = sum_init;
    for (int32 i = 0; i < len; ++i) sum += data[i];
    return sum;
}

/* ── 组包 ── */
static int32 build_packet(uint8 device_addr, uint8 rcmd, uint16 offset,
                         const uint8 *data, uint16 dlen, uint8 *out)
{
    int32 idx = 0;
    out[idx++] = TOF_PREAMBLE;
    out[idx++] = TOF_PREAMBLE;
    out[idx++] = TOF_PREAMBLE;
    out[idx++] = TOF_PREAMBLE;
    out[idx++] = device_addr;
    out[idx++] = rcmd;
    out[idx++] = (uint8)(offset & 0xFF);
    out[idx++] = (uint8)((offset >> 8) & 0xFF);
    out[idx++] = (uint8)(dlen & 0xFF);
    out[idx++] = (uint8)((dlen >> 8) & 0xFF);
    if (dlen && data) {
        memcpy(&out[idx], data, dlen);
        idx += dlen;
    }
    out[idx++] = calc_checksum(0, &out[4], 6 + dlen);
    return idx;
}

/* ── 解析帧 ── */
static int32 parse_frame(const uint8 *payload, int32 len, tof_frame_t *frame)
{
    const int32 per_pt = 15;
    const int32 expected = HW_TOF_POINT_NUM * per_pt + 4;
    if (!payload || !frame || len < expected) return -1;

    for (int32 i = 0; i < HW_TOF_POINT_NUM; ++i) {
        int32 p = i * per_pt;
        tof_raw_point_t *pt = &frame->points[i];
        pt->distance   = (int16)((uint16)payload[p]     | ((uint16)payload[p+1]  << 8));
        pt->noise      =         (uint16)payload[p+2]  | ((uint16)payload[p+3]  << 8);
        pt->peak       = (uint32)payload[p+4] | ((uint32)payload[p+5] << 8) | ((uint32)payload[p+6] << 16) | ((uint32)payload[p+7] << 24);
        pt->confidence = payload[p+8];
        pt->intg       = (uint32)payload[p+9] | ((uint32)payload[p+10] << 8) | ((uint32)payload[p+11] << 16) | ((uint32)payload[p+12] << 24);
        pt->reftof     = (int16)((uint16)payload[p+13] | ((uint16)payload[p+14] << 8));
    }

    int32 tsp = HW_TOF_POINT_NUM * per_pt;
    frame->timestamp = (uint32)payload[tsp] | ((uint32)payload[tsp+1] << 8) | ((uint32)payload[tsp+2] << 16) | ((uint32)payload[tsp+3] << 24);
    return 0;
}

/* ── 提取最近高度 ── */
static void extract_height(void)
{
    float min_dist = 1e9f;
    uint8  min_conf = 0;

    for (int32 i = 0; i < HW_TOF_POINT_NUM; ++i) {
        uint8 conf = s_frame.points[i].confidence;
        int16 d   = s_frame.points[i].distance;
        if (conf >= HW_TOF_CONF_MIN && d > 0 && (float)d < min_dist) {
            min_dist = (float)d;
            min_conf = conf;
        }
    }

    if (min_conf >= HW_TOF_CONF_MIN) {
        s_height = min_dist * HW_TOF_DIST_SCALE;
        s_seq++;
    }
}

/* ── 处理完整帧 ── */
static void process_data(const uint8 *payload, int32 len, uint8 rcmd)
{
    if (rcmd == TOF_CMD_GET_DISTANCE) {
        tof_frame_t temp;
        if (parse_frame(payload, len, &temp) == 0) {
            s_frame = temp;
            extract_height();
        }
    }
}

/* ── 字节级状态机 ── */
static void feed_byte(uint8 byte)
{
    switch (s_state) {
    case S_WAIT_PREAMBLE:
        if (byte == TOF_PREAMBLE) {
            s_preamble_cnt = 1;
            s_rx_idx = 0;
            memset(s_rx_buf, 0, sizeof(s_rx_buf));
            s_rx_buf[s_rx_idx++] = byte;
            s_state = S_PREAMBLE_COUNT;
        }
        break;
    case S_PREAMBLE_COUNT:
        if (byte == TOF_PREAMBLE && s_preamble_cnt < TOF_PREAMBLE_COUNT) {
            s_rx_buf[s_rx_idx++] = byte;
            s_preamble_cnt++;
            if (s_preamble_cnt == TOF_PREAMBLE_COUNT) s_state = S_ADDR;
        } else if (byte == TOF_PREAMBLE) {
            s_preamble_cnt = 1;
            s_rx_idx = 0;
            memset(s_rx_buf, 0, sizeof(s_rx_buf));
            s_rx_buf[s_rx_idx++] = byte;
        } else {
            reset_parser();
        }
        break;
    case S_ADDR:
        s_rx_buf[s_rx_idx++] = byte;
        s_state = S_CMD;
        break;
    case S_CMD:
        s_cmd = byte;
        s_rx_buf[s_rx_idx++] = byte;
        s_state = S_OFFSET_LO;
        break;
    case S_OFFSET_LO:
        s_rx_buf[s_rx_idx++] = byte;
        s_state = S_OFFSET_HI;
        break;
    case S_OFFSET_HI:
        s_rx_buf[s_rx_idx++] = byte;
        s_state = S_LEN_LO;
        break;
    case S_LEN_LO:
        s_rx_buf[s_rx_idx++] = byte;
        s_data_len = byte;
        s_state = S_LEN_HI;
        break;
    case S_LEN_HI:
        s_rx_buf[s_rx_idx++] = byte;
        s_data_len |= ((uint16)byte << 8);
        if (s_data_len > (uint16)(HW_TOF_RX_BUF - TOF_HEADER_SIZE - 1)) {
            reset_parser();
            break;
        }
        s_state = (s_data_len == 0) ? S_CHECKSUM : S_PAYLOAD;
        break;
    case S_PAYLOAD:
        if (s_rx_idx < HW_TOF_RX_BUF) s_rx_buf[s_rx_idx++] = byte;
        if (s_rx_idx >= TOF_HEADER_SIZE + s_data_len) s_state = S_CHECKSUM;
        break;
    case S_CHECKSUM:
        if (s_rx_idx < HW_TOF_RX_BUF) s_rx_buf[s_rx_idx++] = byte;
        if (s_rx_idx > 4) {
            uint8 calc = calc_checksum(0, &s_rx_buf[4], (int32)(s_rx_idx - 5));
            if (calc == s_rx_buf[s_rx_idx - 1]) {
                int32 off = TOF_HEADER_SIZE;
                if (off + s_data_len <= s_rx_idx - 1) {
                    process_data(&s_rx_buf[off], s_data_len, s_cmd);
                }
            }
        }
        reset_parser();
        break;
    default:
        reset_parser();
        break;
    }
}

/* ── 发送命令 ── */
static void send_cmd(uint8 addr, uint8 rcmd, uint16 offset, const uint8 *data, uint16 dlen)
{
    uint8 tx[64];
    int32 n = build_packet(addr, rcmd, offset, data, dlen, tx);
    uart_write_buffer((uart_index_enum)HW_TOF_UART_INDEX, tx, n);
}

/* ═══════════════════════════════════════════════════════
 *  公开 API
 * ═══════════════════════════════════════════════════════ */

void hal_tof_init(void)
{
    if (s_init) return;
    s_init = true;

    uart_init((uart_index_enum)HW_TOF_UART_INDEX, HW_TOF_BAUDRATE,
              (uart_tx_pin_enum)HW_TOF_TX,
              (uart_rx_pin_enum)HW_TOF_RX);
    uart_rx_trigger_interrupt((uart_index_enum)HW_TOF_UART_INDEX, 1);
    uart_rx_interrupt((uart_index_enum)HW_TOF_UART_INDEX, 1);

    reset_parser();
    s_height = 0.0f;

    system_delay_ms(50);
    send_cmd(0, TOF_CMD_GET_DISTANCE, 0, NULL, 0);
}

void hal_tof_callback(void)
{
    uint8 byte;
    while (uart_query_byte((uart_index_enum)HW_TOF_UART_INDEX, &byte)) {
        feed_byte(byte);
    }
}

tof_data_t hal_tof_read(void)
{
    tof_data_t d;
    d.height = s_height;
    d.seq    = s_seq;
    d.fresh  = (s_seq != s_last_seq);
    s_last_seq = s_seq;
    return d;
}
