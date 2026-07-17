#include "gcs_comm.h"
#include "hal/uart/hal_uart.h"
#include "app/test/test.h"
#include "config.h"
#include <string.h>
#include <math.h>

/* ── 帧: AA 55 | cmd | len | payload[len] | xor ── */
#define FRM_HDR0  0xAA
#define FRM_HDR1  0x55

/* GCS 命令 ID */
#define CMD_PARAM_WRITE  0x30
#define CMD_ATTITUDE     0x34
#define CMD_ARM          0x35
#define CMD_PATROL_ON       0x36
#define CMD_TELEM_TOGGLE    0x37
#define CMD_DISARM          0x38
#define CMD_PATROL_OFF      0x39
#define CMD_WP_PATROL_ON    0x3E   /* 巡点模式启停 */
#define CMD_WP_PATROL_OFF   0x3F
#define CMD_TEST         0x3A   /* 启动测试: pay[0]=类型(0=电机) */
#define CMD_TEST_STOP    0x3B   /* 停止测试 */
#define CMD_LOOP_ENABLE  0x3C   /* 环使能: pay[0]=bitmask */
#define CMD_RC_ENABLE    0x3D   /* 遥控开关: pay[0]=0/1 */
#define CMD_TELEM        0x40
#define CMD_TELEM_VEL    0x44

#define RX_BUF_SIZE  32

/* ── 运行时参数 ── */
volatile float gcs_param[GCS_PARAM_COUNT];
volatile uint8 gcs_param_dirty;
volatile uint16 gcs_loop_enable = 0xFFFF;   /* 默认: 全部启用 */
volatile uint8 gcs_rc_enable    = 0;      /* 默认: 遥控关闭 */

/*
 * s_default — 默认参数值, 与 gcs_comm.h enum 严格逐一对齐 (GCS_PARAM_COUNT=88)
 *
 * 增删参数时:
 *   1. 先改 gcs_comm.h enum
 *   2. 再改本数组 (注释标注的索引范围必须与 enum 一致)
 *   3. python scripts/gen_param_ids.py && python scripts/gen_param_ids.py --cross-check
 */
static const float s_default[GCS_PARAM_COUNT] = {
    /*  0-5: 平衡-角速度环 (6) */
    BAL_GYRO_BW2_FC, BAL_GYRO_D_ERR_BW2_FC,
    BAL_GYRO_PID_KP, BAL_GYRO_PID_KI, BAL_GYRO_PID_KD, (float)BAL_GYRO_PERIOD,
    /*  6-11: 平衡-角度环 (6) */
    BAL_ANGLE_D_BW2_FC,
    BAL_ANGLE_PID_KP, BAL_ANGLE_PID_KI, BAL_ANGLE_PID_KD, (float)BAL_ANGLE_PERIOD,
    BAL_ANG_REF_BW2_FC,
    /* 12-19: 平衡-速度环 P (8) */
    BAL_SPEED_BW2_FC, BAL_SPEED_D_ERR_BW2_FC,
    BAL_SPEED_PID_KP, BAL_SPEED_PID_KI, BAL_SPEED_PID_KD, (float)BAL_SPEED_PERIOD,
    20.0f,   /* PID_BAL_SPEED_LIMIT */
    3.0f,    /* PID_BAL_SPEED_I_LIMIT */
    /* 20-25: 平衡-位置环 P (6) */
    BAL_POS_P_BW2_FC, BAL_POS_P_D_BW2_FC,
    BAL_POS_P_KP, BAL_POS_P_KI, BAL_POS_P_KD, (float)BAL_POS_P_PERIOD,
    /* 26-31: 平衡-位置环 R (6) */
    BAL_POS_R_BW2_FC, BAL_POS_R_D_BW2_FC,
    BAL_POS_R_KP, BAL_POS_R_KI, BAL_POS_R_KD, (float)BAL_POS_R_PERIOD,
    /* 32-37: 高度-高度环 (6) */
    HGT_HEIGHT_BW2_FC, HGT_HEIGHT_D_BW2_FC,
    HGT_HEIGHT_PID_KP, HGT_HEIGHT_PID_KI, HGT_HEIGHT_PID_KD, (float)HGT_HEIGHT_PERIOD,
    /* 38-43: 高度-速度环 (6) */
    HGT_VEL_BW2_FC, HGT_VEL_D_BW2_FC,
    HGT_VEL_PID_KP, HGT_VEL_PID_KI, HGT_VEL_PID_KD, (float)HGT_VEL_PERIOD,
    /* 44-48: 转向-角度环 (5) */
    TURN_ANGLE_D_BW2_FC,
    TURN_ANGLE_PID_KP, TURN_ANGLE_PID_KI, TURN_ANGLE_PID_KD, (float)TURN_ANGLE_PERIOD,
    /* 49-54: 转向-角速度环 (6) */
    TURN_GYRO_BW2_FC, TURN_GYRO_D_ERR_BW2_FC,
    TURN_GYRO_PID_KP, TURN_GYRO_PID_KI, TURN_GYRO_PID_KD, (float)TURN_GYRO_PERIOD,
    /* 55: 悬停 (1) */
    0.15f,   /* PID_HOVER_DUTY */
    /* 56-58: IMU 安装校准 (3) */
    0.0f, 0.0f, 0.0f,   /* PID_IMU_MOUNT_ROLL/PITCH/YAW_DEG */
    /* 59-60: 航向估计 (2) */
    0.5f, 0.02f,         /* PID_YAW_P, PID_BEARING_FILT_ALPHA */
    /* 61: 目标高度 (1) */
    100.0f,              /* PID_TARGET_HEIGHT */
    /* 62-64: TD 滤波 (3) */
    250.0f, 0.06f, 0.2f, /* PID_TD_R, PID_TD_H0, PID_TD_EMA */
    /* 65-66: 相机安装 (2) */
    CAM_A_ALPHA_DEG,
#ifdef CAM_B_ALPHA_DEG
    CAM_B_ALPHA_DEG,
#else
    CAM_A_ALPHA_DEG,     /* 单摄占位 */
#endif
    /* 67-69: 级联限幅 (3) */
    30.0f,   /* PID_BAL_POS_SPD_LIMIT  — 位置→速度, 0=不限 */
    30.0f,   /* PID_BAL_ANG_RATE_LIMIT — 角度→角速度, 0=不限 */
    1.0f,    /* PID_BAL_RATE_DUTY_LIMIT — 角速度→占空比, 0=不限 */
    /* 70-75: 轨迹规划 (6) */
    TRAJ_V_MAX,          /* PID_TRAJ_V_MAX     — 最大速度 cm/s */
    TRAJ_A_MAX,          /* PID_TRAJ_A_MAX     — 加速度 cm/s² */
    0.0f,                /* PID_TRAJ_TARGET_N  — 目标北 cm */
    0.0f,                /* PID_TRAJ_TARGET_W  — 目标西 cm */
    1.0f,                /* PID_TRAJ_KFF       — 速度前馈系数 */
    0.0f,                /* PID_TRAJ_KFF_ACC   — 加速度前馈系数 */
    /* 76-79: TD 速度估计 (4) */
    200.0f,              /* PID_AB_TD_R_FWD  — 前向加速度上限 cm/s² */
    0.05f,               /* PID_AB_TD_H0_FWD — 前向滤波因子 s */
    200.0f,              /* PID_AB_TD_R_LEFT — 侧向加速度上限 cm/s² */
    0.05f,               /* PID_AB_TD_H0_LEFT — 侧向滤波因子 s */
    /* 80-87: 速度环 R(roll) (8) */
    25.0f,               /* PID_BAL_SPEED_R_BW2_FC */
    25.0f,               /* PID_BAL_SPEED_R_D_ERR_BW2_FC */
    0.0f,                /* PID_BAL_SPEED_R_KP */
    0.0f,                /* PID_BAL_SPEED_R_KI */
    0.0f,                /* PID_BAL_SPEED_R_KD */
    20.0f,               /* PID_BAL_SPEED_R_PERIOD */
    20.0f,               /* PID_BAL_SPEED_R_LIMIT */
    3.0f,                /* PID_BAL_SPEED_R_I_LIMIT */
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
    case CMD_WP_PATROL_ON:  s_cmd.wp_patrol = true;  s_cmd_seq++; break;
    case CMD_WP_PATROL_OFF: s_cmd.wp_patrol = false; s_cmd_seq++; break;
    case CMD_TELEM_TOGGLE:  s_cmd.telem_en = !s_cmd.telem_en; s_cmd_seq++; break;
    case CMD_TEST:
        if (len >= 1) test_start(pay[0]);
        break;
    case CMD_TEST_STOP:
        test_stop();
        break;
    case CMD_LOOP_ENABLE:   /* 0x3C: pay[0:1]=bitmask LE */
        if (len >= 2) gcs_loop_enable = pay[0] | ((uint16)pay[1] << 8);
        else if (len >= 1) gcs_loop_enable = pay[0];
        break;
    case CMD_RC_ENABLE:     /* 0x3D: pay[0]=0/1 */
        if (len >= 1) gcs_rc_enable = pay[0] ? 1 : 0;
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
    gcs_loop_enable = 0xFFFF;    /* 默认: 全部启用 */
    gcs_rc_enable    = 0;       /* 默认: 遥控关闭 */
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
