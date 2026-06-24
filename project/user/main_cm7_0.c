#include "zf_common_headfile.h"
#include "app/tasks/tasks.h"

int main(void) {
    clock_init(SYSTEM_CLOCK_250M);
    debug_init();

    tasks_init();
    tasks_arm();

    while (true) {
        /* 主循环空闲, 全部工作在 PIT ISR 中完成 */
    }
}
