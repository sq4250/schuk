/**
 * beacon_state.c — beacon 共享状态初始化
 */
#include "beacon_state.h"
#include <string.h>

bk_shared_t g_bk;

void bk_state_init(void) {
    memset(&g_bk, 0, sizeof(g_bk));
}
