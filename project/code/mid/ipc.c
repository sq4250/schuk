#include "zf_common_headfile.h"
#include "ipc.h"
#include <string.h>
#include "cachel1_armv7.h"

#pragma location = ".global_ram_data"
static vision_share_t vision_share;

void vision_share_init(void) {
    vision_share.seq = 0;
    vision_share.timestamp = 0;
    vision_share.v_found = false;
    __DSB();
}

static void cache_clean(void) {
    SCB_CleanDCache_by_Addr(&vision_share, sizeof(vision_share));
}

static void cache_invalidate(void) {
    SCB_InvalidateDCache_by_Addr(&vision_share, sizeof(vision_share));
}

void vision_share_write(const detection_result_t *det) {
    uint32 seq = vision_share.seq + 1;
    __DSB();  vision_share.seq = seq;  __DSB();

    vision_share.timestamp++;
    vision_share.v_found = det->v_found;
    vision_share.v_center_pixel_x = det->v_center_pixel_x;
    vision_share.v_center_pixel_y = det->v_center_pixel_y;
    vision_share.v_dir_pixel_x = det->v_dir_pixel_x;
    vision_share.v_dir_pixel_y = det->v_dir_pixel_y;

    uint16 n = det->circle_count;
    if (n > VISION_MAX_CIRCLES) n = VISION_MAX_CIRCLES;
    vision_share.circle_count = n;
    for (uint16 i = 0; i < n; i++) {
        vision_share.circles[i].pixel_x = det->circles[i].pixel_x;
        vision_share.circles[i].pixel_y = det->circles[i].pixel_y;
    }

    __DSB();  vision_share.seq = seq + 1;  __DSB();
    cache_clean();
}

bool vision_share_poll(uint32 *last_ts) {
    cache_invalidate();
    uint32 ts = vision_share.timestamp;
    __DSB();
    if (ts == *last_ts) return false;
    *last_ts = ts;
    return true;
}

void vision_share_copy(vision_share_t *out) {
    uint32 s1, s2;
    do {
        do {
            cache_invalidate();
            s1 = vision_share.seq;
            __DSB();
        } while (s1 & 1);

        out->timestamp         = vision_share.timestamp;
        out->v_found           = vision_share.v_found;
        out->v_center_pixel_x  = vision_share.v_center_pixel_x;
        out->v_center_pixel_y  = vision_share.v_center_pixel_y;
        out->v_dir_pixel_x     = vision_share.v_dir_pixel_x;
        out->v_dir_pixel_y     = vision_share.v_dir_pixel_y;
        out->circle_count      = vision_share.circle_count;
        for (uint16 i = 0; i < out->circle_count; i++) {
            out->circles[i].pixel_x = vision_share.circles[i].pixel_x;
            out->circles[i].pixel_y = vision_share.circles[i].pixel_y;
        }

        __DSB();
        s2 = vision_share.seq;
    } while (s1 != s2);
}
