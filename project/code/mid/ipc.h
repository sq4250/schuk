#pragma once

#include "types.h"
#include "core/image/image.h"

#define VISION_MAX_CIRCLES 8

typedef struct {
    int16 pixel_x;
    int16 pixel_y;
} VisionPoint;

typedef struct {
    uint32 seq;
    uint32 timestamp;
    bool v_found;
    int16 v_center_pixel_x;
    int16 v_center_pixel_y;
    float v_dir_pixel_x;
    float v_dir_pixel_y;
    uint16 circle_count;
    VisionPoint circles[VISION_MAX_CIRCLES];
} VisionShare;

void vision_share_init(void);
void vision_share_write(const DetectionResult *det);
bool vision_share_read(VisionShare *out, uint32 *last_timestamp);
