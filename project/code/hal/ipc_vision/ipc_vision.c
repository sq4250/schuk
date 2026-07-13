#include "zf_common_headfile.h"
#include "ipc_vision.h"
#include <string.h>
#include "cachel1_armv7.h"

/* ═══════════════════════════════════════════════════════════════
 *  共享内存 — 参照 schuker-pilot-adrc-ver/mid/ipc.c
 *
 *  vision_share 放在 .global_ram_data, 双核可访问.
 *  seqlock: 写前置 seq 为奇数, 写完后置偶数.
 *  读端等偶数 seq, 读后检查 seq 没变 = 数据一致.
 *  cache: Core 1 写后 clean, Core 0 读前 invalidate.
 * ═══════════════════════════════════════════════════════════════ */

#pragma location = ".global_ram_data"
static vision_share_t vision_share;

void vision_share_init(void) {
    memset(&vision_share, 0, sizeof(vision_share));
    __DSB();
}

/* ── Core 1 写 ── */

static void cache_clean(void) {
    SCB_CleanDCache_by_Addr(&vision_share, sizeof(vision_share));
}

void vision_share_write(const vision_share_t *det) {
    uint32 seq = vision_share.seq + 1;   /* 奇数: 写入中 */
    __DSB();
    vision_share.seq = seq;
    __DSB();

    vision_share.timestamp++;
    vision_share.v_found      = det->v_found;
    vision_share.v_center_px  = det->v_center_px;
    vision_share.v_center_py  = det->v_center_py;
    vision_share.v_dir_px     = det->v_dir_px;
    vision_share.v_dir_py     = det->v_dir_py;
    vision_share.circle_count = det->circle_count;
    uint16 n = det->circle_count;
    if (n > VISION_MAX_CIRCLES) n = VISION_MAX_CIRCLES;
    for (uint16 i = 0; i < n; i++)
        vision_share.circles[i] = det->circles[i];

    __DSB();
    vision_share.seq = seq + 1;   /* 偶数: 写入完成 */
    __DSB();

    cache_clean();
}

/* ── Core 0 读 ── */

static void cache_invalidate(void) {
    SCB_InvalidateDCache_by_Addr(&vision_share, sizeof(vision_share));
}

bool vision_share_read(vision_share_t *out, uint32 *last_timestamp) {
    uint32 s1, s2;

    do {
        do {
            cache_invalidate();
            s1 = vision_share.seq;
            __DSB();
        } while (s1 & 1);   /* 等写入完成 */

        out->timestamp    = vision_share.timestamp;
        out->v_found      = vision_share.v_found;
        out->v_center_px  = vision_share.v_center_px;
        out->v_center_py  = vision_share.v_center_py;
        out->v_dir_px     = vision_share.v_dir_px;
        out->v_dir_py     = vision_share.v_dir_py;
        out->circle_count = vision_share.circle_count;
        uint16 n = out->circle_count;
        if (n > VISION_MAX_CIRCLES) n = VISION_MAX_CIRCLES;
        for (uint16 i = 0; i < n; i++)
            out->circles[i] = vision_share.circles[i];

        __DSB();
        s2 = vision_share.seq;
    } while (s1 != s2);   /* 读期间没被篡改 */

    if (out->timestamp == *last_timestamp) return false;
    *last_timestamp = out->timestamp;
    return true;
}
