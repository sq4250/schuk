#ifndef _ALGO_BALANCE_H_
#define _ALGO_BALANCE_H_

#include "pid.h"

void balance_control_pitch_angle_vel_init(const pid_controller_t *data);
void balance_control_pitch_angle_init(const pid_controller_t *data);
void balance_control_roll_angle_vel_init(const pid_controller_t *data);
void balance_control_roll_angle_init(const pid_controller_t *data);

float balance_control_pitch();
float balance_control_roll();

#endif