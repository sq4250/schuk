#include "gcs_comm.h"
#include "hal/uart/hal_uart.h"
#include "app/test/test.h"
#include <string.h>
#include <math.h>

/* ── 帧: AA 55 | cmd | len | payload[len] | xor ── */
#define FRM_HDR0  0xAA
#define FRM_HDR1  0x55

/* GCS 命令 ID */
#define CMD_PARAM_WRITE  0x30
#define CMD_ATTITUDE     0x34
#define CMD_ARM          0x35
#define CMD_PATROL_ON    0x36
#define CMD_TELEM_TOGGLE 0x37
#define CMD_DISARM       0x38
#define CMD_PATROL_OFF   0x39
#define CMD_TEST         0x3A   /* 启动测试: pay[0]=类型(0=电机) */
#define CMD_TEST_STOP    0x3B   /* 停止测试 */
#define CMD_LOOP_ENABLE  0x3C   /* 环使能: pay[0]=bitmask */
#define CMD_TELEM        0x40
#define CMD_TELEM_VEL    0x44

#define RX_BUF_SIZE  32

/* ── 运行时参数 ── */
volatile float gcs_param[GCS_PARAM_COUNT];
volatile uint8 gcs_param_dirty;
volatile uint8 gcs_loop_enable = 0xFF;   /* 默认: 全部启用 */

static const float s_default[GCS_PARAM_COUNT] = {
    /*  0-5: 平衡-角速度环 (Nyquist=500Hz) */
    500.0f,      /*  0: BAL_GYRO_BW2_FC        */
    500.0f,      /*  1: BAL_GYRO_D_ERR_BW2_FC  */
    0.0f,      /*  2: BAL_GYRO_KP            */
    0.0f,      /*  3: BAL_GYRO_KI            */
    0.0f,      /*  4: BAL_GYRO_KD            */
    1.0f,      /*  5: BAL_GYRO_PERIOD         */
    /*  6-10: 平衡-角度环 (Nyquist=100Hz) */
    100.0f,      /*  6: BAL_ANGLE_D_BW2_FC     */
    0.0f,      /*  7: BAL_ANGLE_KP           */
    0.0f,      /*  8: BAL_ANGLE_KI           */
    0.0f,      /*  9: BAL_ANGLE_KD           */
    5.0f,     /* 10: BAL_ANGLE_PERIOD          */
    /* 11-16: 平衡-速度环 (Nyquist=25Hz) */
    25.0f,      /* 11: BAL_SPEED_BW2_FC       */
    25.0f,      /* 12: BAL_SPEED_D_ERR_BW2_FC */
    0.0f,      /* 13: BAL_SPEED_KP           */
    0.0f,      /* 14: BAL_SPEED_KI           */
    0.0f,      /* 15: BAL_SPEED_KD           */
    20.0f,     /* 16: BAL_SPEED_PERIOD        */
    /* 17-21: 平衡-位置环 (Nyquist=12.5Hz) */
    12.5f,      /* 17: BAL_POS_D_BW2_FC       */
    0.0f,      /* 18: BAL_POS_KP             */
    0.0f,      /* 19: BAL_POS_KI             */
    0.0f,      /* 20: BAL_POS_KD             */
    40.0f,     /* 21: BAL_POS_PERIOD          */
    /* 22-27: 高度-高度环 (Nyquist≈15.2Hz) */
    15.2f,      /* 22: HGT_HEIGHT_BW2_FC      */
    15.2f,      /* 23: HGT_HEIGHT_D_BW2_FC    */
    0.0f,      /* 24: HGT_HEIGHT_KP          */
    0.0f,      /* 25: HGT_HEIGHT_KI          */
    0.0f,      /* 26: HGT_HEIGHT_KD          */
    33.0f,     /* 27: HGT_HEIGHT_PERIOD       */
    /* 28-33: 高度-速度环 (Nyquist=100Hz) */
    100.0f,      /* 28: HGT_VEL_BW2_FC         */
    100.0f,      /* 29: HGT_VEL_D_BW2_FC       */
    0.0f,      /* 30: HGT_VEL_KP             */
    0.0f,      /* 31: HGT_VEL_KI             */
    0.0f,      /* 32: HGT_VEL_KD             */
    5.0f,      /* 33: HGT_VEL_PERIOD          */
    /* 34-38: 转向-角度环 (Nyquist=100Hz) */
    100.0f,      /* 34: TURN_ANGLE_D_BW2_FC    */
    0.0f,      /* 35: TURN_ANGLE_KP          */
    0.0f,      /* 36: TURN_ANGLE_KI          */
    0.0f,      /* 37: TURN_ANGLE_KD          */
    5.0f,      /* 38: TURN_ANGLE_PERIOD       */
    /* 39-44: 转向-角速度环 (Nyquist=500Hz) */
    500.0f,      /* 39: TURN_GYRO_BW2_FC       */
    500.0f,      /* 40: TURN_GYRO_D_ERR_BW2_FC */
    0.0f,      /* 41: TURN_GYRO_KP           */
    0.0f,      /* 42: TURN_GYRO_KI           */
    0.0f,      /* 43: TURN_GYRO_KD           */
    1.0f,      /* 44: TURN_GYRO_PERIOD        */
    /* 45: 悬停油门 */
    0.15f,     /* 45: HOVER_DUTY             */
    /* 46-48: IMU 安装 */
    0.0f,      /* 46: IMU_MOUNT_ROLL_DEG     */
    0.0f,      /* 47: IMU_MOUNT_PITCH_DEG    */
    0.0f,      /* 48: IMU_MOUNT_YAW_DEG      */
    /* 49-50: 航向估计 */
    0.5f,      /* 49: YAW_P                  */
    0.02f,     /* 50: BEARING_FILT_ALPHA     */
    /* 51-54: 视觉滤波 */
    20.0f,     /* 51: VISION_DT              */
    5.0f,      /* 52: VISION_BW2_FC          */
    0.7f,      /* 53: VISION_AB_ALPHA        */
    0.05f,     /* 54: VISION_AB_BETA         */
    /* 55: 目标 */
    100.0f,    /* 55: TARGET_HEIGHT           */
};

/* ── 内部状态 ── */
static gcs_cmd_t s_cmd;
static uint32   s_cmd_seq;   /* seqlock */

static uint8  s_buf[RX_BUF_SIZE];
static uint8  s_pos;
static uint8  s_state;       /* 0=等AA, 1=等55, 2=收数据 */
static uint8  s_need;        /* 总帧长 */

/* ── 帧调度 ── */
static void dispatch(uint8 cmd, const uint8 *pay, uint8 len) {
    switch (cmd) {
    case CMD_PARAM_WRITE:   /* 0x30: id(u8) + value(f32) */
        if (len == 5) {
            uint8 id = pay[0];
            if (id < GCS_PARAM_COUNT) {
                memcpy((void *)&gcs_param[id], &pay[1], 4);
                gcs_param_dirty = 1;
            }
        }
        break;
    case CMD_ATTITUDE:      /* 0x34: roll pitch yaw_rate throttle (f32×4) */
        if (len == 16) {
            memcpy(&s_cmd.roll,     &pay[0],  4);
            memcpy(&s_cmd.pitch,    &pay[4],  4);
            memcpy(&s_cmd.yaw_rate, &pay[8],  4);
            memcpy(&s_cmd.throttle, &pay[12], 4);
            s_cmd_seq++;
        }
        break;
    case CMD_ARM:           s_cmd.armed = true;   s_cmd_seq++; break;
    case CMD_DISARM:        s_cmd.armed = false;  s_cmd_seq++; break;
    case CMD_PATROL_ON:     s_cmd.patrol = true;  s_cmd_seq++; break;
    case CMD_PATROL_OFF:    s_cmd.patrol = false; s_cmd_seq++; break;
    case CMD_TELEM_TOGGLE:  s_cmd.telem_en = !s_cmd.telem_en; s_cmd_seq++; break;
    case CMD_TEST:
        if (len >= 1) test_start(pay[0]);
        break;
    case CMD_TEST_STOP:
        test_stop();
        break;
    case CMD_LOOP_ENABLE:   /* 0x3C: pay[0]=bitmask */
        if (len >= 1) gcs_loop_enable = pay[0];
        break;
    default: break;
    }
}

/* ── UART ISR 逐字节送入 ── */
void gcs_feed(uint8 byte) {
    switch (s_state) {
    case 0:   /* 等 AA */
        if (byte == FRM_HDR0) { s_buf[0] = byte; s_pos = 1; s_state = 1; }
        break;
    case 1:   /* 等 55 */
        if (byte == FRM_HDR1) { s_buf[1] = byte; s_pos = 2; s_state = 2; }
        else if (byte == FRM_HDR0) { s_buf[0] = byte; s_pos = 1; }
        else { s_state = 0; }
        break;
    case 2:   /* 收剩余字节 */
        s_buf[s_pos++] = byte;
        if (s_pos == 4) {        /* 读到 len 字段 */
            s_need = 5 + s_buf[3];
            if (s_need > RX_BUF_SIZE) { s_state = 0; break; }
        }
        if (s_pos >= 4 && s_pos == s_need) {
            /* XOR 校验 */
            uint8 x = 0;
            for (int j = 0; j < 2 + s_buf[3]; j++) x ^= s_buf[2 + j];
            if (x == s_buf[s_need - 1]) {
                dispatch(s_buf[2], &s_buf[4], s_buf[3]);
            }
            s_state = 0;
        }
        break;
    }
}

/* ── 初始化 ── */
void gcs_init(void) {
    memcpy((void *)gcs_param, s_default, sizeof(s_default));
    memset(&s_cmd, 0, sizeof(s_cmd));
    s_cmd.throttle = 100.0f;   /* 默认高度 1m */
    gcs_loop_enable = 0xFF;    /* 默认: 全部启用 */
    s_state = 0;
    s_pos   = 0;
    uart_cb_add(UART_CH_GCS, gcs_feed);
}

/* ── 无锁一致性读 ── */
gcs_cmd_t gcs_get_cmd(void) {
    gcs_cmd_t out;
    uint32 s1, s2;
    do {
        s1  = s_cmd_seq;
        out = s_cmd;
        s2  = s_cmd_seq;
    } while (s1 != s2);
    return out;
}

/* ── 发送遥测 (CMD 0x40, 20Hz, 帧尾 \r\n) ── */
void gcs_send(float roll, float pitch, float yaw, float height) {
    uint8 buf[23];
    buf[0] = FRM_HDR0;
    buf[1] = FRM_HDR1;
    buf[2] = CMD_TELEM;
    buf[3] = 16;

    memcpy(&buf[4],  &roll,   4);
    memcpy(&buf[8],  &pitch,  4);
    memcpy(&buf[12], &yaw,    4);
    memcpy(&buf[16], &height, 4);

    uint8 x = 0;
    for (int j = 0; j < 18; j++) x ^= buf[2 + j];
    buf[20] = x;
    buf[21] = 0x0D;
    buf[22] = 0x0A;

    uart_write(UART_CH_GCS, buf, 23);
}

/* ── 发送 TOF 遥测 (CMD 0x41) ── */
void gcs_send_tof(float tof_cm, float vel, float pos, float fz) {
    uint8 buf[23];
    buf[0] = FRM_HDR0;
    buf[1] = FRM_HDR1;
    buf[2] = 0x41;
    buf[3] = 16;

    memcpy(&buf[4],  &tof_cm, 4);
    memcpy(&buf[8],  &vel,    4);
    memcpy(&buf[12], &pos,    4);
    memcpy(&buf[16], &fz,     4);

    uint8 x = 0;
    for (int j = 0; j < 18; j++) x ^= buf[2 + j];
    buf[20] = x;
    buf[21] = 0x0D;
    buf[22] = 0x0A;

    uart_write(UART_CH_GCS, buf, 23);
}

/* ── 发送姿态遥测 (CMD 0x42, 6×f32) ── */
void gcs_send_att(float roll, float pitch, float yaw, float ax, float ay, float az, float gx, float gy, float gz) {
    uint8 buf[43];
    buf[0] = FRM_HDR0;
    buf[1] = FRM_HDR1;
    buf[2] = 0x42;
    buf[3] = 36;

    memcpy(&buf[4],  &roll,  4);
    memcpy(&buf[8],  &pitch, 4);
    memcpy(&buf[12], &yaw,   4);
    memcpy(&buf[16], &ax,    4);
    memcpy(&buf[20], &ay,    4);
    memcpy(&buf[24], &az,    4);
    memcpy(&buf[28], &gx,    4);
    memcpy(&buf[32], &gy,    4);
    memcpy(&buf[36], &gz,    4);

    uint8 x = 0;
    for (int j = 0; j < 38; j++) x ^= buf[2 + j];
    buf[40] = x;
    buf[41] = 0x0D;
    buf[42] = 0x0A;

    uart_write(UART_CH_GCS, buf, 43);
}

/* ── 发送图像板在线状态 (CMD 0x43, 2×u8) ── */
void gcs_send_imgb(uint8 online_a, uint8 online_b) {
    uint8 buf[9];
    buf[0] = FRM_HDR0;
    buf[1] = FRM_HDR1;
    buf[2] = 0x43;
    buf[3] = 2;

    buf[4] = online_a;
    buf[5] = online_b;

    uint8 x = 0;
    for (int j = 0; j < 4; j++) x ^= buf[2 + j];
    buf[6] = x;
    buf[7] = 0x0D;
    buf[8] = 0x0A;

    uart_write(UART_CH_GCS, buf, 9);
}

/* ── 发送水平速度 (CMD 0x44): vn vw speed (cm/s, f32×3) ── */
void gcs_send_vel(float vn, float vw) {
    float spd = sqrtf(vn*vn + vw*vw);
    uint8 buf[19];
    buf[0] = FRM_HDR0;
    buf[1] = FRM_HDR1;
    buf[2] = 0x44;
    buf[3] = 12;

    memcpy(&buf[4],  &vn,  4);
    memcpy(&buf[8],  &vw,  4);
    memcpy(&buf[12], &spd,  4);

    uint8 x = 0;
    for (int j = 0; j < 14; j++) x ^= buf[2 + j];
    buf[16] = x;
    buf[17] = 0x0D;
    buf[18] = 0x0A;

    uart_write(UART_CH_GCS, buf, 19);
}
