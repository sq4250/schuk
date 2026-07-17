#pragma once

#include "zf_common_typedef.h"

void tasks_init(void);
void task_attitude(void);    /* PIT_CH0 1kHz */
void task_vert(void);        /* PIT_CH1 1kHz */
void task_control(void);     /* PIT_CH2 1kHz */
void task_ab_vel(void);      /* PIT_CH10 100Hz */
void task_aux(void);         /* PIT_CH11 50Hz */
void task_car(void);         /* PIT_CH12 20Hz — 车端通信 */
void tasks_arm(void);
void tasks_disarm(void);
