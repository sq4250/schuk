#include "zf_common_headfile.h"

int main(void) {
    clock_init(SYSTEM_CLOCK_250M);
    debug_info_init();
    while (true) {}
}
