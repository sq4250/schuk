#pragma once

#include "zf_common_typedef.h"

void bearing_init(void);

/* 每帧调用: 从 car + perception 计算航向观测, 输入 yaw_est
 * gyro[3] = {gx, gy, gz} 去偏后的机体角速度 */
void bearing_update(const float gyro[3]);

/* 本帧直接观测值 (视觉原始, 未经 KF, rad/cm) */
float bearing_pos_pitch(void);   /* V 中心 ground pitch方向 (cm) */
float bearing_pos_roll(void);    /* V 中心 ground roll方向 (cm) */
float bearing_dir_pitch(void);   /* V 方向 ground pitch分量 */
float bearing_dir_roll(void);    /* V 方向 ground roll分量 */
float bearing_yaw_obs(void);     /* V 航向观测 (rad) */
float bearing_alpha(void);       /* V 在 ground 系中的角度 (rad) */
float bearing_world_n(void);     /* 飞机 world 北 (cm) */
float bearing_world_w(void);     /* 飞机 world 西 (cm) */
uint8  bearing_has_v(void);         /* 本帧是否检测到 V */
uint8  bearing_circles_fed(void);   /* 本帧喂入 tracker 的圆点数 */
void   bearing_flow_vel(float *vf, float *vl);  /* 光流法速度 cm/s */
