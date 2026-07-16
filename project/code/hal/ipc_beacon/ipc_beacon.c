#include "zf_common_headfile.h"
#include "ipc_beacon.h"
#include <string.h>
#include "cachel1_armv7.h"

/* ═══════════════════════════════════════════════════════════════
 *  共享内存 — 参照 ipc_vision.c
 *
 *  ipc_beacon 放在 .global_ram_data, 双核可访问.
 *  seqlock: 写前置 seq 为奇数, 写完后置偶数.
 *  读端等偶数 seq, 读后检查 seq 没变 = 数据一致.
 *  cache: M7_0 写后 clean, M7_1 读前 invalidate.
 * ═══════════════════════════════════════════════════════════════ */

/* ⚠️  .global_ram_data 必须出现在链接脚本中, 且双核均可访问.
 *    如果链接脚本未定义此段, 编译不会报错但运行时会 HardFault.
 *    参考: libraries/sdk/tviibh4m/src/system/system_tviibh4m_cm7.c */
#pragma location = ".global_ram_data"
static ipc_beacon_t ipc_beacon;

/* ⚠️  双核都必须调用 init:
 *    M7_0: 确保共享内存 BSS 零化 (写前)
 *    M7_1: 第一次 cache_invalidate 读回全0而非随机值 */
void ipc_beacon_init(void) {
    memset(&ipc_beacon, 0, sizeof(ipc_beacon));
    __DSB();
}

/* ── M7_0 写 ── */

static void cache_clean(void) {
    SCB_CleanDCache_by_Addr(&ipc_beacon, sizeof(ipc_beacon));
}

/* ⚠️  调用者必须在 M7_0 上运行.
 *    cache_clean 只在写端执行, 依赖 SCB 寄存器对 CM7_0 可见.
 *    如果从 CM7_1 调用此函数, cache clean 无效, 读者读到过期数据. */
void ipc_beacon_write(const ipc_beacon_t *data) {
    uint32 s = ipc_beacon.seq + 1;   /* 奇数: 写入中 */
    __DSB();
    ipc_beacon.seq = s;
    __DSB();

    ipc_beacon.timestamp     = data->timestamp;
    ipc_beacon.beacon_count  = data->beacon_count;
    ipc_beacon.selected_slot = data->selected_slot;
    ipc_beacon.target_body_fwd  = data->target_body_fwd;
    ipc_beacon.target_body_left = data->target_body_left;
    ipc_beacon.search_valid     = data->search_valid;
    ipc_beacon.search_world_n   = data->search_world_n;
    ipc_beacon.search_world_w   = data->search_world_w;
    ipc_beacon.car_world_n      = data->car_world_n;
    ipc_beacon.car_world_w      = data->car_world_w;

    uint8 n = data->beacon_count;
    if (n > IPC_BEACON_MAX) n = IPC_BEACON_MAX;
    for (uint8 i = 0; i < n; i++)
        ipc_beacon.beacons[i] = data->beacons[i];

    __DSB();
    ipc_beacon.seq = s + 1;   /* 偶数: 写入完成 */
    __DSB();

    cache_clean();
}

/* ── M7_1 读 ── */

static void cache_invalidate(void) {
    SCB_InvalidateDCache_by_Addr(&ipc_beacon, sizeof(ipc_beacon));
}

/* ⚠️  调用者必须在 M7_1 上运行.
 *    cache_invalidate 只在读端执行.
 *    返回 false = 数据未更新 (timestamp 不变).
 *    返回 true 不代表数据一定变了 — timestamp 可能回绕 (uint32, ~49天@1kHz). */
bool ipc_beacon_read(ipc_beacon_t *out, uint32 *last_timestamp) {
    uint32 s1, s2;

    do {
        do {
            cache_invalidate();
            s1 = ipc_beacon.seq;
            __DSB();
        } while (s1 & 1);   /* 等写入完成 */

        out->timestamp     = ipc_beacon.timestamp;
        out->beacon_count  = ipc_beacon.beacon_count;
        out->selected_slot = ipc_beacon.selected_slot;
        out->target_body_fwd  = ipc_beacon.target_body_fwd;
        out->target_body_left = ipc_beacon.target_body_left;
        out->search_valid     = ipc_beacon.search_valid;
        out->search_world_n   = ipc_beacon.search_world_n;
        out->search_world_w   = ipc_beacon.search_world_w;
        out->car_world_n      = ipc_beacon.car_world_n;
        out->car_world_w      = ipc_beacon.car_world_w;

        uint8 n = out->beacon_count;
        if (n > IPC_BEACON_MAX) n = IPC_BEACON_MAX;
        for (uint8 i = 0; i < n; i++)
            out->beacons[i] = ipc_beacon.beacons[i];

        __DSB();
        s2 = ipc_beacon.seq;
    } while (s1 != s2);   /* 读期间没被篡改 */

    if (out->timestamp == *last_timestamp) return false;
    *last_timestamp = out->timestamp;
    return true;
}
