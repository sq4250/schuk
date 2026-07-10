#pragma once

#include "zf_common_typedef.h"

void bearing_init(void);

/* 每帧调用: 从 car + perception 计算航向观测, 输入 yaw_est */
void bearing_update(void);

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
