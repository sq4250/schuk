#include "zf_common_headfile.h"

int main(void) {
    clock_init(SYSTEM_CLOCK_250M);
    debug_info_init();

    /* 图像处理已迁移至外部图像板, Core 1 空闲 */
    while (true) {}
}
