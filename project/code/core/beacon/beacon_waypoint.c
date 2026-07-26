#include "beacon_waypoint.h"
#include "beacon_state.h"

uint8 waypoint_gen_all(uint8 slot_ids[6]) {
    uint8 n = 0;
    for (uint8 i = 0; i < g_bk.beacon_count && n < 6; i++) {
        if (g_bk.beacons[i].state == BK_ST_LIT)
            slot_ids[n++] = i;
    }
    return n;
}
