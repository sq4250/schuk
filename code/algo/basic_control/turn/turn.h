#ifndef _ALGO_BASIC_CONTROL_TURN_H_
#define _ALGO_BASIC_CONTROL_TURN_H_

#include "zf_common_typedef.h"

void turn_control_angle_vel_init(float *data);
void turn_control_angle_init(float *data);

float turn_control();

#endif