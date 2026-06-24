#pragma once

void tasks_init(void);
void task_flight_control(void);   /* 1kHz ISR: 姿态/估计/感知/控制 */
void tasks_arm(void);
void tasks_disarm(void);
