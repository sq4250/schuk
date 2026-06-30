#pragma once

#include "zf_common_typedef.h"

extern volatile uint8 csv_pending;
extern char csv_line[64];

void tasks_init(void);
void task_flight_control(void);   /* 1kHz ISR: 姿态/估计/感知/控制 */
void tasks_arm(void);
void tasks_disarm(void);
