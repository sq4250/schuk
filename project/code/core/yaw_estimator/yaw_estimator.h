#pragma once

#include "types.h"

void yaw_est_init(void);
void yaw_est_update(const nav_state_t *ns);
void yaw_est_correct(float yaw_obs);
float  yaw_est_get(void);
float  yaw_est_last_obs(void);
