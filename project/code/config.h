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
 *  航向估计
 * ================================================================ */
#define YAW_P                      0.5f
#define BEARING_FILT_ALPHA         0.02f

/* ================================================================
 *  视觉位置滤波
 * ================================================================ */
#define VISION_DT                  20.0f
#define VISION_BW2_FC              5.0f
#define VISION_AB_ALPHA            0.7f
#define VISION_AB_BETA             0.05f

/* ================================================================
 *  垂直速度估计 (Kalman)
 * ================================================================ */
#define ZVEL_Y_LIMIT            35.0f
#define ZVEL_LOCK_TIMES         20
#define ZVEL_LOCK_UPDATE_ALPHA  0.8f
#define ZVEL_OFFSET_X           50.0f
#define ZVEL_OFFSET_Y           0.0f
#define ZVEL_OFFSET_Z           0.0f
#define ZVEL_NOISE_VEL          0.01f
#define ZVEL_NOISE_BIAS         0.001f
#define ZVEL_NOISE_TOF          4.0f
#define ZVEL_PERIOD_ACCEL        1
#define ZVEL_PERIOD_TOF          20
