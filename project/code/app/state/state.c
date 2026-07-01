#include "state.h"

static volatile uint8 s_flag;

uint8 state_get_flag(void)     { return s_flag; }
void  state_set_flag(uint8 v)  { s_flag = v; }
