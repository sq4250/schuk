#pragma once

#include "zf_common_typedef.h"

extern volatile uint8 dbg_pending;
extern volatile uint8 aux_pending;
extern char dbg_line[128];

void tasks_init(void);
void task_attitude(void);    /* PIT_CH0 1kHz — IMU + 姿态 + predict */
void task_vert(void);        /* PIT_CH1 1kHz — 垂直估计 */
void task_control(void);     /* PIT_CH2 1kHz — 控制 + 混控 */
void task_perception(void);  /* PIT_CH11 1kHz — 双摄 poll + 观测融合 */
void task_aux(void);         /* PIT_CH10 50Hz — GCS / 调参 / 调试 */
void tasks_arm(void);
void tasks_disarm(void);
