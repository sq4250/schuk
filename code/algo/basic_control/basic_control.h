#ifndef _ALGO_BASIC_CONTROL_H_
#define _ALGO_BASIC_CONTROL_H_

#include "zf_common_typedef.h"

void basic_control_init();
void basic_control_callback();
void basic_control_update_pid_params(uint8 pid_index, const float *params);

#endif