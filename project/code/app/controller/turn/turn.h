#pragma once
#include "zf_common_typedef.h"
#include "pid.h"
#include "filter.h"

void  trn_init(void);
void  trn_loop(void);
void  trn_reset(void);
float trn_out(void);
void  trn_set(float yaw_rate);
void  trn_freeze(void);
void  trn_thaw(void);
