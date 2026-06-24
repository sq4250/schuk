#include "zf_common_headfile.h"
#include "core/image/image.h"
#include "mid/ipc.h"

int main(void) {
    clock_init(SYSTEM_CLOCK_250M);
    debug_info_init();

    mt9v03x_init();
    vision_share_init();

    while (true) {
        if (mt9v03x_finish_flag) {
            __disable_irq();
            image_binary((uint8 *)mt9v03x_image, MT9V03X_W, MT9V03X_H, BINARY_THRESHOLD);
            detection_result_t result = image_detect((uint8 (*)[IMG_W])mt9v03x_image);
            vision_share_write(&result);
            __enable_irq();
            mt9v03x_finish_flag = 0;
        }
    }
}
