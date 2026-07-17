/**
 * beacon_state.c — 单核信标状态
 */
#include "beacon_state.h"
#include <string.h>

bk_shared_t g_bk;

void bk_state_init(void) {
    memset(&g_bk, 0, sizeof(g_bk));
}
