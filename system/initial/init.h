#ifndef SYSTEM_INITIAL_H_
#define SYSTEM_INITIAL_H_

#include "zf_common_typedef.h"
#include "stp23l.h"
#include "motor.h"
#include "beep.h"

void system_init(void);

extern stp23l_obj_t stp23l;
extern motor_obj_t lf, lb, rf, rb;
extern beep_obj_t beep;

#endif