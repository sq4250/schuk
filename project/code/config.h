#pragma once

#include "utils/phys_const.h"

/* ================================================================
 *  视觉 & 图像参数
 * ================================================================ */
/* ── 相机内参 ── */
#define CAM_K_DEG_PER_PIX         0.7933f
#define CAM_CX                    94.0f
#define CAM_CY                    60.0f
#define V_DIR_PX_STEP             15

/* ── 相机安装角 (相机系→机体 NWU, °) ──
 *   pitch: 镜头俯角, 0=正下, +前倾
 *   roll:  镜头侧倾, +右倾
 *   yaw:   传感器旋转, +CCW (俯视)                             */
#define CAM_MOUNT_PITCH_DEG       0.0f
#define CAM_MOUNT_ROLL_DEG        0.0f
#define CAM_MOUNT_YAW_DEG         0.0f

/* ── IMU 安装校准 (传感器系→机体 NWU, °) ── */
#define IMU_MOUNT_ROLL_DEG        0.0f
#define IMU_MOUNT_PITCH_DEG       0.0f
#define IMU_MOUNT_YAW_DEG         0.0f

/* ================================================================
 *  目标跟踪
 * ================================================================ */
#define TRACKER_MAX_POINTS         8
#define TRACKER_MATCH_DIST         50.0f
#define TRACKER_KEEP_ALIVE_LONG    50
#define TRACKER_KEEP_ALIVE_FAST     5
#define TRACKER_REACH_DIST         10.0f

/* ================================================================
 *  航向估计 (Yaw Estimator)
 * ================================================================ */
#define YAW_P                      0.5f
#define BEARING_FILT_ALPHA         0.02f

/* ================================================================
 *  视觉位置滤波 (World Estimator)
 * ================================================================ */
#define VISION_DT                  20.0f
#define VISION_BW2_FC              5.0f
#define VISION_AB_ALPHA            0.7f
#define VISION_AB_BETA             0.05f

/* ================================================================
 *  平衡控制器 — 按环分组
 * ================================================================ */
/* ── 角速度环 ── */
#define BAL_GYRO_BW2_FC          100.0f
#define BAL_GYRO_D_ERR_BW2_FC    16.0f
#define BAL_GYRO_PID_KP          3.0f
#define BAL_GYRO_PID_KI          0.3f
#define BAL_GYRO_PID_KD          0.02f
#define BAL_GYRO_PERIOD          1
/* ── 角度环 ── */
#define BAL_ANGLE_D_BW2_FC       16.0f
#define BAL_ANGLE_PID_KP         5.0f
#define BAL_ANGLE_PID_KI         0.0f
#define BAL_ANGLE_PID_KD         0.05f
#define BAL_ANGLE_PERIOD         1
/* ── 速度环 ── */
#define BAL_SPEED_BW2_FC         30.0f
#define BAL_SPEED_D_ERR_BW2_FC   3.0f
#define BAL_SPEED_PID_KP         0.9f
#define BAL_SPEED_PID_KI         0.0f
#define BAL_SPEED_PID_KD         0.009f
#define BAL_SPEED_PERIOD         15
/* ── 位置环 ── */
#define BAL_POS_D_BW2_FC         5.0f
#define BAL_POS_PID_KP           0.0f
#define BAL_POS_PID_KI           0.0f
#define BAL_POS_PID_KD           0.0f
#define BAL_POS_PERIOD           30

/* ================================================================
 *  高度控制器 — 按环分组
 * ================================================================ */
/* ── 高度环 ── */
#define HGT_HEIGHT_BW2_FC        50.0f
#define HGT_HEIGHT_D_BW2_FC      5.0f
#define HGT_HEIGHT_PID_KP        0.003f
#define HGT_HEIGHT_PID_KI        0.0005f
#define HGT_HEIGHT_PID_KD        0.002f
#define HGT_HEIGHT_PERIOD        33
/* ── 速度环 ── */
#define HGT_VEL_BW2_FC           10.0f
#define HGT_VEL_D_BW2_FC         30.0f
#define HGT_VEL_PID_KP           0.9f
#define HGT_VEL_PID_KI           0.0f
#define HGT_VEL_PID_KD           0.009f
#define HGT_VEL_PERIOD            5

/* ================================================================
 *  转向控制器 — 按环分组
 * ================================================================ */
/* ── 角度环 ── */
#define TURN_ANGLE_D_BW2_FC      48.0f
#define TURN_ANGLE_PID_KP        5.0f
#define TURN_ANGLE_PID_KI        0.0f
#define TURN_ANGLE_PID_KD        0.05f
#define TURN_ANGLE_PERIOD         5
/* ── 角速度环 ── */
#define TURN_GYRO_BW2_FC         48.0f
#define TURN_GYRO_D_ERR_BW2_FC   32.0f
#define TURN_GYRO_PID_KP         3.0f
#define TURN_GYRO_PID_KI         0.3f
#define TURN_GYRO_PID_KD         0.02f
#define TURN_GYRO_PERIOD          1

