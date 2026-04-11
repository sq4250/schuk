#include "../code/system/platform.h"

#if defined(ZF_PLATFORM_CYT4BB7) && defined(CY_CORE_CM7_1)

#include "zf_common_headfile.h"
#include "zf_device_tft180.h"
#include "zf_device_mt9v03x.h"
#include "init.h"
#include "marker_detection.h"

int main(void)
{
    clock_init(SYSTEM_CLOCK_250M);
    system_log_init();

    system_init_cm7_1();

    SYS_LOGI("CM7_1", "init done");

    detection_result_t img_result;

    while (true)
    {
        if(mt9v03x_finish_flag)
        {
            // 显示灰度图像（可选）
            #if 1
            tft180_show_gray_image(0, 0, (const uint8 *)mt9v03x_image, MT9V03X_W, MT9V03X_H,
                                  tft180_width_max, tft180_height_max, 0);
            #endif
            // 1. 图像二值化
            image_binary((uint8 *)mt9v03x_image, MT9V03X_W, MT9V03X_H, BINARY_THRESHOLD);
            img_result = marker_detect((uint8_t (*)[IMG_W])mt9v03x_image);
            
            shared_detection_result_write(&img_result);
            marker_draw_v_shape(&img_result);
            mt9v03x_finish_flag = 0;
        }
    }
}

#endif
