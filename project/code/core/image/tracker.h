#pragma once

#include "types.h"

void tracker_init(void);
void tracker_update(const vec2f_t *detections, uint8 n);
bool tracker_get_cur(vec2f_t *out, float ref_x, float ref_y);
bool tracker_get_nxt(vec2f_t *out, float ref_x, float ref_y);
bool tracker_has_target(void);
