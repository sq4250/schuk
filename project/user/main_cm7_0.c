#include "zf_common_headfile.h"
#include "app/tasks/tasks.h"
#include "hal/tof/hal_tof.h"

int main(void) {
    clock_init(SYSTEM_CLOCK_250M);
    debug_init();

    tasks_init();

    while (true) {
        if (tof_poll_req) {
            tof_poll_req = 0;
            hal_tof_callback();
        }
        if (aux_pending) {
            aux_pending = 0;
            task_aux();
        }
        if (dbg_pending) { dbg_pending = 0; printf("%s", dbg_line); }
    }
}
