#ifndef SYSTEM_INITIAL_H_
#define SYSTEM_INITIAL_H_

#include "zf_common_typedef.h"
#include "stp23l.h"
#include "motor.h"

void system_init(void);

extern stp23l_obj_t stp23l;
extern motor_obj_t pf, rb, rf, pb;

#endif