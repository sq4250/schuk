#ifndef _ALGO_BASIC_CONTROL_TURN_H_
#define _ALGO_BASIC_CONTROL_TURN_H_

#include "zf_common_typedef.h"
#include "pid.h"

void turn_control_angle_vel_init(const pid_controller_t *data);
void turn_control_angle_init(const pid_controller_t *data);

float turn_control();

#endif