#pragma once

#include "zf_common_typedef.h"
#include "pid.h"
#include "filter.h"
#include "height.h"

void  balance_init(void);
void  balance_control_loop(void);
void  balance_reset(void);

float balance_get_pitch_output(void);
float balance_get_roll_output(void);

void  balance_set_target(float pitch_angle, float roll_angle);

void  balance_freeze(void);
void  balance_thaw(void);
