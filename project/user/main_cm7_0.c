#include "zf_common_headfile.h"
#include "app/tasks/tasks.h"
#include "hal/tof/hal_tof.h"

int main(void) {
    clock_init(SYSTEM_CLOCK_250M);
    debug_init();

    tasks_init();
    // tft180_init();
    // tft180_show_string(0, 0, "test");

    while (true) {
        if (tof_poll_req) {
            tof_poll_req = 0;
            hal_tof_callback();
        }
    }
}
