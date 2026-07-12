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

/* ── TOF 安装校准 ──
 *
 * 传感器坐标系 (右手, VL53L8CX):
 *   +Z = 光轴方向, 指向场景 (出射到地面)
 *   +X = 芯片 pin1 方向 (需按封装确认)
 *   +Y = Z×X (右手系)
 *
 * 安装 (朝下, 光轴沿 body−Z):
 *   sensor +Z → body −Z  (朝下)
 *   sensor +X → body ?   (由 TOF_MOUNT_YAW_DEG 定义, 绕 body Z)
 *   sensor +Y → 右手系确定
 *
 * TOF_MOUNT_YAW_DEG: sensor X 轴在 body XY 平面内相对 body+X 的旋转角 (°)
 *   0° = sensor X 指向前方 (body+X)
 *  正值 = 绕 body+Z (上望下时顺时针) 旋转
 *
 * TOF_MOUNT_MIRROR: 0=右手系, 1=镜像 (改变传感器 XY 平面手性)
 *
 * 4×4 zone 约定:
 *   索引 k = i*4 + j, i=row(0..3), j=col(0..3)
 *   row 0 = sensor Y 负方向 (对应当前安装: 右)
 *   col 0 = sensor X 负方向 (对应当前安装: 后)
 *   → 各区出射角: θx = (j−1.5)·FoV/4, θy = (i−1.5)·FoV/4  (传感器系)
 *
 * ═══════════════════════════════════════════════════════════════
 *  手动标定步骤 (无需机械测量, 通过飞行数据对齐):
 *
 *  1. 设定初始值: TOF_MOUNT_YAW_DEG=0, TOF_MOUNT_MIRROR=0
 *  2. 悬停/低速飞行, 机体需有一定倾斜 (≥5° roll 或 pitch)
 *  3. 调用 iekf_tof_calibrate() 获取对比:
 *       tof_roll_deg   vs  iekf_roll_deg
 *       tof_pitch_deg  vs  iekf_pitch_deg
 *       yaw_err_deg  (TOF vs IMU 在 XY 平面的角差)
 *  4. 如果 yaw_err_deg 显著 ≠ 0 (如 |err| > 2°):
 *       增大 TOF_MOUNT_YAW_DEG, 重新编译, 重复步骤 2-4
 *  5. 如果 roll/pitch 符号反了:
 *       切换 TOF_MOUNT_MIRROR (0↔1), 重新回到步骤 3
 *  6. 当 tof_roll ≈ iekf_roll, tof_pitch ≈ iekf_pitch, yaw_err ≈ 0 时完成
 *
 *  注意: body FLU, 单位 cm.  地面 z=0 平坦假设.
 *        yaw 只有在机体倾斜时才可观测, 水平悬停时无法标定.
 * ═══════════════════════════════════════════════════════════════ */
#define TOF_MOUNT_YAW_DEG     0.0f     /* 旋转角 (°) */
#define TOF_MOUNT_MIRROR      0        /* 0|1: 1=镜像 (改变传感器XY平面手性) */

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

#define CAM_A_THETA1_DEG   0.0f     /* 方位角: 0=前方 */
#define CAM_A_D1_CM        0.0f     /* TODO: bodyZ上垂足高度 (cm) */
#define CAM_A_ALPHA_DEG  135.0f     /* bodyZ→光轴角度 (°), 135=前倾45° */
#define CAM_A_A_CM         0.0f     /* bodyZ→光轴距离 (cm), 中轴线=0 */
#define CAM_A_THETA2_DEG   0.0f     /* sensor 绕光轴旋转 (°) */
#define CAM_A_D2_CM        0.0f     /* TODO: 垂足→sensor 沿光轴 (cm) */

#define CAM_B_THETA1_DEG 180.0f     /* 方位角: 180=后方 */
#define CAM_B_D1_CM        0.0f     /* TODO: bodyZ上垂足高度 (cm) */
#define CAM_B_ALPHA_DEG  135.0f     /* bodyZ→光轴角度 (°), 135=后倾45° */
#define CAM_B_A_CM         0.0f     /* bodyZ→光轴距离 (cm), 中轴线=0 */
#define CAM_B_THETA2_DEG   0.0f     /* sensor 绕光轴旋转 (°) */
#define CAM_B_D2_CM        0.0f     /* TODO: 垂足→sensor 沿光轴 (cm) */

/* ── IMU 安装校准 (传感器系→机体 NWU, °) ── */
#define IMU_MOUNT_ROLL_DEG        0.0f
#define IMU_MOUNT_PITCH_DEG       0.0f
#define IMU_MOUNT_YAW_DEG         0.0f

/* ── V 形标记在小车系中的朝向偏移 ──
 *   0° = V 开口朝后 (车头), 180° = V 开口朝前 (车尾) */
#define V_YAW_OFFSET_DEG          0.0f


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
/* ── 速度环 (Nyquist=25Hz) ── */
#define BAL_SPEED_BW2_FC         25.0f
#define BAL_SPEED_D_ERR_BW2_FC   25.0f
#define BAL_SPEED_PID_KP         0.0f
#define BAL_SPEED_PID_KI         0.0f
#define BAL_SPEED_PID_KD         0.0f
#define BAL_SPEED_PERIOD         20
/* ── 位置环 (Nyquist=12.5Hz) ── */
#define BAL_POS_D_BW2_FC         12.5f
#define BAL_POS_PID_KP           0.0f
#define BAL_POS_PID_KI           0.0f
#define BAL_POS_PID_KD           0.0f
#define BAL_POS_PERIOD           40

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
 *  世界位置估计 — 视觉+IMU Kalman
 * ================================================================ */
#define WORLD_EST_ACC_BW2_FC     10.0f     /* 水平比力低通截止 (Hz) */
#define WORLD_EST_R_DUAL          1.0f     /* 双路融合量测噪声 σ≈1cm */
#define WORLD_EST_R_SINGLE        2.0f     /* 单路量测噪声 σ≈1.4cm */

