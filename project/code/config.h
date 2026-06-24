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
 *  平衡控制器 (Balance Controller)
 * ================================================================ */
#define BAL_GYRO_BW2_FS          1000.0f
#define BAL_GYRO_BW2_FC          100.0f
#define BAL_GYRO_D_ERR_LPF       0.1f
#define BAL_ANGLE_D_LPF          0.1f
#define BAL_SPEED_LPF            0.8f
#define BAL_SPEED_D_ERR_LPF      0.2f
#define BAL_SPEED_BW2_FS         66.0f
#define BAL_SPEED_BW2_FC         30.0f
#define BAL_SPEED_D_ERR_BW2_FS   66.0f
#define BAL_SPEED_D_ERR_BW2_FC   3.0f
#define BAL_POS_D_BW2_FS         40.0f
#define BAL_POS_D_BW2_FC         5.0f

/* ================================================================
 *  高度控制器 (Height Controller)
 * ================================================================ */
#define HGT_VEL_LPF              0.5f
#define HGT_VEL_D_LPF            0.1f
#define HGT_HEIGHT_LPF           0.1f
#define HGT_HEIGHT_D_LPF         0.2f
#define HGT_HEIGHT_D_BW2_FS      100.0f
#define HGT_HEIGHT_D_BW2_FC      5.0f
#define HGT_VEL_BW2_FS           200.0f
#define HGT_VEL_BW2_FC           10.0f
#define HGT_VEL_D_BW2_FS         200.0f
#define HGT_VEL_D_BW2_FC         30.0f
#define HGT_HEIGHT_BW2_FS        100.0f
#define HGT_HEIGHT_BW2_FC        50.0f

/* ================================================================
 *  转向控制器 (Turn Controller)
 * ================================================================ */
#define TURN_GYRO_LPF            0.3f
#define TURN_GYRO_D_ERR_LPF      0.2f
#define TURN_ANGLE_D_LPF         0.3f

