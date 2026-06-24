#pragma once

#include "zf_common_typedef.h"
#include "pid.h"
#include "filter.h"

#define HEIGHT_LIMIT_MM  (2000.0f)

void  height_init(void);
void  height_control_loop(void);
void  height_reset(void);

float height_get_throttle_output(void);

void  height_set_target(float target_height);
float height_get_target(void);

void  height_freeze(void);
void  height_thaw(void);
