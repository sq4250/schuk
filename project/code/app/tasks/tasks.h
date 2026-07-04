#pragma once

#include "zf_common_typedef.h"

extern volatile uint8 dbg_pending;
extern volatile uint8 aux_pending;
extern char dbg_line[64];

void tasks_init(void);
void task_attitude(void);    /* PIT_CH0 1kHz */
void task_vert(void);        /* PIT_CH1 1kHz */
void task_control(void);     /* 由 task_attitude 调用 */
void task_aux(void);         /* 主循环: 50Hz 杂务 */
void tasks_arm(void);
void tasks_disarm(void);
