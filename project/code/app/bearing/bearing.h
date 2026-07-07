#pragma once

#include "zf_common_typedef.h"

void bearing_init(void);

/* 每帧调用: 从 car + perception 计算航向观测, 输入 yaw_est */
void bearing_update(void);

/* 本帧直接观测值 (视觉原始, 未经 KF, rad/cm) */
float bearing_vc_fwd(void);      /* V 中心 ground fwd (cm) */
float bearing_vc_left(void);     /* V 中心 ground left (cm) */
float bearing_yaw_obs(void);     /* V 航向观测 (rad) */
float bearing_v_alpha(void);     /* V 在 ground 系中的角度 (rad) */
float bearing_v_dir_fwd(void);   /* V 方向 fwd 分量 (ground, 归一化) */
float bearing_v_dir_left(void);  /* V 方向 left 分量 (ground, 归一化) */
float bearing_pos_n(void);       /* 飞机 world 北向观测 (cm) */
float bearing_pos_w(void);       /* 飞机 world 西向观测 (cm) */
uint8  bearing_has_v(void);      /* 本帧是否检测到 V */
