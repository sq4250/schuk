#ifndef _ALGO_BASIC_CONTROL_HEIGHT_H_
#define _ALGO_BASIC_CONTROL_HEIGHT_H_

#include "zf_common_typedef.h"
#include "pid.h"

void height_control_init(const pid_controller_t *data);
float height_control();

#endif