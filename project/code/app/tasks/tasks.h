#pragma once
#include "zf_common_typedef.h"

void tasks_init(void);

/* ── 1kHz 状态估计: IMU→姿态(Mahony+yawKF)+垂直KF ── */
void task_est(void);

/* ── 200Hz 视觉管线: 图像→感知→航向修正→速度→信标 ── */
void task_vis(void);

/* ── 1kHz 控制+混控 ── */
void task_ctrl(void);

/* ── 50Hz 辅助: 解锁·调参·遥控·遥测 ── */
void task_aux(void);

/* ── 20Hz 车端通信 ── */
void task_car(void);

void tasks_arm(void);
void tasks_disarm(void);
