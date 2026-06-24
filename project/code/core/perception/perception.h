#pragma once

#include "types.h"

void perception_init(void);

/* 50Hz: read vision → yaw calibrate → world position → tracker */
bool perception_update(const nav_state_t *ns);
