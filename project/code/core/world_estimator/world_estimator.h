#pragma once

#include "types.h"

void world_est_init(void);
void world_est_set_car(float wx, float wy, float ax, float ay);
const drone_world_state_t *world_est_get_car(void);

void world_est_set_position(float wx, float wy);
const drone_world_state_t *world_est_get(void);
void world_est_stop(void);
