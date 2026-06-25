#pragma once

#include "zf_common_typedef.h"
#include "pid.h"
#include "filter.h"

void  turn_init(void);
void  turn_control_loop(void);
void  turn_reset(void);
float turn_get_output(void);
void  turn_set_target(float yaw_rate);

void  turn_freeze(void);
void  turn_thaw(void);
