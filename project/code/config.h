#pragma once

#include "utils/phys_const.h"

/* ═══════════════════════════════════════════════════════════════
 *  硬件配置 — 不上位机
 * ═══════════════════════════════════════════════════════════════ */

/* ── 地面站 UART ── */
#define HW_GCS_UART_INDEX     UART_0
#define HW_GCS_UART_BAUDRATE  115200
#define HW_GCS_UART_TX        UART0_TX_P00_1
#define HW_GCS_UART_RX        UART0_RX_P00_0

/* ── 车机 UART ── */
#define HW_CAR_UART_INDEX     UART_2
#define HW_CAR_UART_BAUDRATE  115200
#define HW_CAR_UART_TX        UART2_TX_P10_1
#define HW_CAR_UART_RX        UART2_RX_P10_0

/* ── TOF VL53L8CX (I2C, 朝下安装, 多区测距地面) ── */
#define HW_TOF_CEILING_CM   280    /* 楼层天花板高度 cm */
#define HW_TOF_I2C_SCL      P05_2  /* 复用原 UART TX */
#define HW_TOF_I2C_SDA      P05_3  /* 复用原 UART RX */
#define HW_TOF_XSHUT        P05_1  /* LPn/XSHUT */
#define HW_TOF_I2C_DELAY    150    /* 软 I2C 延时 */
#define HW_TOF_POINT_NUM    16     /* 4x4 模式 */
#define HW_TOF_CONF_MIN     1      /* 未使用, 保留兼容 */
#define HW_TOF_DIST_SCALE   0.1f   /* mm → cm */

/* ── 相机内参 (图像板已不再做 pixel→ray, CYT4 本地转换) ── */
#define CAM_IMG_W         188
#define CAM_IMG_H         120
#define CAM_K_DEG_PER_PIX 0.8026f
// #define CAM_K_DEG_PER_PIX 0.753f
#define CAM_CX            (CAM_IMG_W / 2.0f)
#define CAM_CY            (CAM_IMG_H / 2.0f)

/* ── 图像板 A UART (cam1, P13_0-1) ── */
#define HW_IMGA_UART  UART_3
#define HW_IMGA_BAUD  230400
#define HW_IMGA_TX    UART3_TX_P13_1
#define HW_IMGA_RX    UART3_RX_P13_0

/* ── 图像板 B UART (cam2, P02_0-1) ── */
#define HW_IMGB_UART  UART_5
#define HW_IMGB_BAUD  230400
#define HW_IMGB_TX    UART5_TX_P02_1
#define HW_IMGB_RX    UART5_RX_P02_0

/* ── 电机 PWM ── */
#define HW_MOTOR_PWM_FREQ   50
#define HW_MOTOR_PULSE_IDLE 500
#define HW_MOTOR_PULSE_MAX  1000
#define HW_MOTOR_ARM_MS     2000
#define HW_MOTOR_CH_FR      TCPWM_CH05_P04_1
#define HW_MOTOR_CH_BR      TCPWM_CH04_P04_0
#define HW_MOTOR_CH_BL      TCPWM_CH09_P05_0
#define HW_MOTOR_CH_FL      TCPWM_CH15_P07_1

/* ── IMU 型号 ── */
#define HW_IMU_TYPE         IMU_660RC

/* ═══════════════════════════════════════════════════════════════
 *  可调参数 — 上位机可调 (与 params.ts 同步)
 * ═══════════════════════════════════════════════════════════════ */

/* ================================================================
 *  相机安装 (DH 参数, 机体系 NWU/FLU)
 *
 *  body → J1 → J2 → camera sensor
 *
 *  J1: θ₁=绕bodyZ旋转(水平方位), d₁=沿bodyZ偏移(垂足高度)
 *  J2: α=绕X扭转(光轴离bodyZ角度), a=沿X平移(Z轴到光轴距离)
 *      θ₂=绕光轴旋转(sensor), d₂=沿光轴平移(垂足到sensor)
 *
 *  nose cam: 安装在机头, 光轴前下方45°
 *  tail cam: 安装在机尾, 光轴后下方45° (前后对称)
 * ================================================================ */

#define SINGLE_CAM              /* 单摄模式 */

#define CAM_A_THETA1_DEG   0.0f     /* 方位角: 0=前方 */
#define CAM_A_D1_CM        7.0f     /* bodyZ上垂足高度 (cm) */
#define CAM_A_ALPHA_DEG    180.0f   /* bodyZ→光轴角度 (°), 135=前倾45° */
#define CAM_A_A_CM         0.0f     /* bodyZ→光轴距离 (cm), 中轴线=0 */
#define CAM_A_THETA2_DEG   180.0f   /* sensor 绕光轴旋转 (°) */
#define CAM_A_D2_CM        12.0f    /* 垂足→sensor 沿光轴 (cm) */

#ifndef SINGLE_CAM
#define CAM_B_THETA1_DEG   180.0f   /* 方位角: 180=后方 */
#define CAM_B_D1_CM        7.0f     /* bodyZ上垂足高度 (cm) */
#define CAM_B_ALPHA_DEG    150.0f   /* bodyZ→光轴角度 (°), 135=后倾45° */
#define CAM_B_A_CM         0.0f     /* bodyZ→光轴距离 (cm), 中轴线=0 */
#define CAM_B_THETA2_DEG   180.0f   /* sensor 绕光轴旋转 (°) */
#define CAM_B_D2_CM        12.0f    /* 垂足→sensor 沿光轴 (cm) */
#endif

/* ── IMU 安装校准 (传感器系→机体 NWU, °) ── */
#define IMU_MOUNT_ROLL_DEG        0.0f
#define IMU_MOUNT_PITCH_DEG       0.0f
#define IMU_MOUNT_YAW_DEG         0.0f

/* ── 姿态 Mahony 互补滤波 ── */
#define ATT_KP    0.5f    /* P 增益, 加速度计修正强度 */
#define ATT_KI    0.01f   /* I 增益, 陀螺零偏在线追踪 */
#define ATT_ACC_FC 20.0f  /* 加速度计低通截止 (Hz) */

/* ── V 形标记在小车系中的朝向偏移 ──
 *   0° = V 开口朝后 (车头), 180° = V 开口朝前 (车尾) */
#define V_YAW_OFFSET_DEG          180.0f


/* ═══════════════════════════════════════════════════════════════
 *  circle 缓冲区
 * ═══════════════════════════════════════════════════════════════ */
#define TRACKER_MAX_POINTS         8     /* 每路最大 circle 数, 供 perception 缓冲区 */

/* ================================================================
 *  平衡控制器 — 按环分组
 * ================================================================ */
/* ── 角速度环 (Nyquist=500Hz) ── */
#define BAL_GYRO_BW2_FC          500.0f
#define BAL_GYRO_D_ERR_BW2_FC    500.0f
#define BAL_GYRO_PID_KP          0.0f
#define BAL_GYRO_PID_KI          0.0f
#define BAL_GYRO_PID_KD          0.0f
#define BAL_GYRO_PERIOD          1
/* ── 角度环 (Nyquist=100Hz) ── */
#define BAL_ANGLE_D_BW2_FC       100.0f
#define BAL_ANGLE_PID_KP         0.0f
#define BAL_ANGLE_PID_KI         0.0f
#define BAL_ANGLE_PID_KD         0.0f
#define BAL_ANGLE_PERIOD         5
#define BAL_ANG_REF_BW2_FC       20.0f  /* 角度参考低通 */
/* ── 速度环 (Nyquist=25Hz) ── */
#define BAL_SPEED_BW2_FC         25.0f
#define BAL_SPEED_D_ERR_BW2_FC   25.0f
#define BAL_SPEED_PID_KP         0.0f
#define BAL_SPEED_PID_KI         0.0f
#define BAL_SPEED_PID_KD         0.0f
#define BAL_SPEED_PERIOD         20
/* ── 位置环 pitch (Nyquist=12.5Hz) ── */
#define BAL_POS_P_BW2_FC         12.5f
#define BAL_POS_P_D_BW2_FC       12.5f
#define BAL_POS_P_KP             0.0f
#define BAL_POS_P_KI             0.0f
#define BAL_POS_P_KD             0.0f
#define BAL_POS_P_PERIOD         40
/* ── 位置环 roll ── */
#define BAL_POS_R_BW2_FC         12.5f
#define BAL_POS_R_D_BW2_FC       12.5f
#define BAL_POS_R_KP             0.0f
#define BAL_POS_R_KI             0.0f
#define BAL_POS_R_KD             0.0f
#define BAL_POS_R_PERIOD         40
/* ── 级联限幅 ── */
#define BAL_POS_SPD_LIMIT        30.0f  /* 位置→速度 (cm/s) */
#define BAL_ANG_RATE_LIMIT       30.0f  /* 角度→角速度 (°/s) */
#define BAL_RATE_DUTY_LIMIT      1.0f   /* 角速度→占空比 (0~1) */

/* ================================================================
 *  高度控制器 — 按环分组
 * ================================================================ */
/* ── 高度环 (Nyquist≈15.2Hz) ── */
#define HGT_HEIGHT_BW2_FC        15.2f
#define HGT_HEIGHT_D_BW2_FC      15.2f
#define HGT_HEIGHT_PID_KP        0.0f
#define HGT_HEIGHT_PID_KI        0.0f
#define HGT_HEIGHT_PID_KD        0.0f
#define HGT_HEIGHT_PERIOD        33
/* ── 速度环 (Nyquist=100Hz) ── */
#define HGT_VEL_BW2_FC           100.0f
#define HGT_VEL_D_BW2_FC         100.0f
#define HGT_VEL_PID_KP           0.0f
#define HGT_VEL_PID_KI           0.0f
#define HGT_VEL_PID_KD           0.0f
#define HGT_VEL_PERIOD            5

/* ================================================================
 *  转向控制器 — 按环分组
 * ================================================================ */
/* ── 角度环 (Nyquist=100Hz) ── */
#define TURN_ANGLE_D_BW2_FC      100.0f
#define TURN_ANGLE_PID_KP        0.0f
#define TURN_ANGLE_PID_KI        0.0f
#define TURN_ANGLE_PID_KD        0.0f
#define TURN_ANGLE_PERIOD         5
/* ── 角速度环 (Nyquist=500Hz) ── */
#define TURN_GYRO_BW2_FC         500.0f
#define TURN_GYRO_D_ERR_BW2_FC   500.0f
#define TURN_GYRO_PID_KP         0.0f
#define TURN_GYRO_PID_KI         0.0f
#define TURN_GYRO_PID_KD         0.0f
#define TURN_GYRO_PERIOD          1

/* ================================================================
 *  目标
 * ================================================================ */
#define TARGET_HEIGHT             100.0f

/* ================================================================
 *  α-β 水平速度估计 — 视觉位置观测 → 速度
 * ================================================================ */
#define AB_BW2_FC   10.0f   /* bw2 截止频率 Hz */
#define AB_ALPHA    0.3f    /* 位置修正增益 */
#define AB_BETA     0.05f   /* 速度修正增益 */

/* ================================================================
 *  世界位置估计 — 视觉+IMU Kalman (已禁用)
 * ================================================================ */
#define WORLD_EST_ACC_BW2_FC     10.0f     /* 水平比力低通截止 (Hz) */
#define WORLD_EST_R_DUAL          1.0f     /* 双路融合量测噪声 σ≈1cm */
#define WORLD_EST_R_SINGLE        2.0f     /* 单路量测噪声 σ≈1.4cm */

/* ================================================================
 *  轨迹规划器 — 梯形速度剖面
 * ================================================================ */
#define TRAJ_V_MAX    30.0f     /* 最大速度 (cm/s) */
#define TRAJ_A_MAX    30.0f     /* 加速度 (cm/s²) */

/* ═══════════════════════════════════════════════════════════════
 *  地面信标 — 预标定 world 坐标 (cm, NWU)
 *
 *  修改步骤:
 *    1. 改 BEACON_COUNT
 *    2. 添加/删除 BEACON_{N}_N / BEACON_{N}_W 宏
 *    3. 同步 core/beacon_mgr/beacon_mgr.c 的 g_beacon_list[]
 * ═══════════════════════════════════════════════════════════════ */
#define BEACON_COUNT            4
#define BEACON_MATCH_GATE       50.0f   /* 匹配门限 [cm], 测量↔投影超过此距不入对 */
#define BEACON_MAX_RANGE        300.0f  /* 可视圈半径 [cm], 猜点时只选圈内信标 */
#define BEACON_MIN_RANGE         50.0f  /* 到达死区 [cm], 距离小于此视为已到达, 跳过 */
#define BEACON_COOLDOWN_FRAMES     50     /* 到达后冷却帧数 (@100Hz = 0.5s) */
#define BEACON_CLUSTER_RADIUS      300.0f /* 簇判定半径 [cm] */
#define BEACON_SWITCH_THRESHOLD    100.0f /* 目标切换阈值 [cm], 新目标比当前近超过此值才切 */

/* 信标0 */
#define BEACON_0_N   100.0f
#define BEACON_0_W   100.0f

/* 信标1 */
#define BEACON_1_N   300.0f
#define BEACON_1_W   100.0f

/* 信标2 */
#define BEACON_2_N   300.0f
#define BEACON_2_W   300.0f

/* 信标3 */
#define BEACON_3_N   100.0f
#define BEACON_3_W   300.0f

/* ═══════════════════════════════════════════════════════════════
 *  阿克曼小车 — 模型参数 (一切以SI单位, 与小车训练一致)
 *
 *  ⚠️  单位约定:
 *    - config.h 宏: 全部 SI (m, m/s, m/s², rad, rad/s)
 *    - beacon_mgr 内部: cm (历史原因)
 *    - IPC ipc_beacon: m (在 tasks.c 中 ×0.01 转换)
 *    - NN 输入/输出: SI (训练一致)
 *    - CMD 0x10 线协议: a 为 cm/s² (小车端 ×0.01 转 m/s²), omega 为 rad/s
 *    - CMD 0x20 线协议: x,y 为 cm (飞控端 ×0.01 转 m)
 *    单位不一致的转换全部集中在两个地方:
 *      tasks.c → ipc_beacon_publish() (cm→m)
 *      car_master.c → car_send_cmd_action() (m/s²→cm/s² ×100)
 * ═══════════════════════════════════════════════════════════════ */

/* ── 车体几何 ── */
#define CAR_WHEELBASE          0.15f      /* 轴距 L [m] */
#define CAR_INV_WHEELBASE      6.6666667f /* 1/L */

/* ── 4-clamp 限幅 ── */
#define CAR_V_MAX              2.0f       /* 速度上限 [m/s] */
#define CAR_DELTA_MAX          0.4636f    /* 前轮转角上限 [rad] (≈26.5°) */
#define CAR_A_LONG_MAX         1.0f       /* 纵向加速度上限 [m/s²] */
#define CAR_OMEGA_DELTA_MAX   14.0f       /* 前轮转角角速度上限 [rad/s] */

/* ── 航点 ── */
#define CAR_TOL_XY             0.20f      /* 到达容差 [m] */
#define CAR_MAX_WAYPOINTS      16         /* 最大航点数 (TSP) */
#define CAR_WINDOW_SIZE         4         /* waypoint_mgr 持有航点数 (前3进NN, 第4缓冲) */

/* ── 控制器频率 ── */
#define CAR_PLANNER_FREQ       20         /* 规划层频率 [Hz] */
#define CAR_PLANNER_SUBSTEPS   10         /* 每规划周期子步数 (200Hz 运动学) */
#define CAR_CTRL_DT            0.005f     /* 子步周期 = 1/(20×10) = 5ms, 与小车一致 */

/* ── 航点生成 ── */
#define WP_CONFIRM_MS          500        /* 目标点到达确认延时 [ms]
                                             ⚠️  必须 > (信标灯灭物理时间 + IPC 延迟).
                                             500ms 假设: 灯灭 <200ms + IPC 50Hz 最坏 20ms.
                                             如果灯灭需要更久 → 增大此值.
                                             如果灯灭很快 (<100ms) → 可减小, 减少绕回风险. */
#define WP_EXTRAPOLATE_DIST     0.4f       /* 外推航点间距 [m]
                                             ⚠️  太大: 外推点超出场地或 NN 分布外.
                                             太小: 点太密, TSP 可能在相邻点间振荡.
                                             当前值 ~2× CAR_TOL_XY, 合理. */
#define WP_SEARCH_SLOT_ID      254        /* 探索点的特殊 slot_id
                                             ⚠️  不要与任何 beacon slot_id (0..BEACON_COUNT-1)
                                             冲突. BEACON_COUNT 目前=4, 254 安全. */

