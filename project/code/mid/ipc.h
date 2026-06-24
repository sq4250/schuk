#pragma once

#include "types.h"
#include "core/image/image.h"

#define VISION_MAX_CIRCLES 8

typedef struct {
    int16 pixel_x, pixel_y;
} vision_point_t;

typedef struct {
    uint32 seq;
    uint32 timestamp;
    bool v_found;
    int16 v_center_pixel_x, v_center_pixel_y;
    float v_dir_pixel_x, v_dir_pixel_y;
    uint16 circle_count;
    vision_point_t circles[VISION_MAX_CIRCLES];
} vision_share_t;

void vision_share_init(void);
void vision_share_write(const detection_result_t *det);

/* lightweight: timestamp only, no copy — call at 1kHz */
bool vision_share_poll(uint32 *last_ts);

/* full seqlock copy — call only when poll() returned true */
void vision_share_copy(vision_share_t *out);
