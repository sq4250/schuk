#ifndef _ALGO_MIXER_H_
#define _ALGO_MIXER_H_

#include "zf_common_typedef.h"

void mixer_init(void);
void mixer_control_loop(void);
void mixer_set_hover_duty(float duty);   /* [0, 1] */

#endif
