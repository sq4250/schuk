#include "../code/system/platform.h"

#if defined(ZF_PLATFORM_CYT4BB7) && defined(CY_CORE_CM7_1)

#include "zf_common_headfile.h"
#include "zf_device_tft180.h"
#include "zf_device_mt9v03x.h"
#include "init.h"
#include "image_process.h"

int main(void)
{
    clock_init(SYSTEM_CLOCK_250M);
    system_log_init();

    system_init_cm7_1();

    SYS_LOGI("CM7_1", "init done");

    uint32_t counter = 0;
    while (true)
    {
        // 等待摄像头图像采集完成
        // if(mt9v03x_finish_flag)
        // {
            // 1. 图像二值化
            // image_binary(mt9v03x_image[0], MT9V03X_W, MT9V03X_H, BINARY_THRESHOLD);

            // // 2. 查找最大白色连通域
            // RegionInfo region;
            // find_largest_region(mt9v03x_image[0], MT9V03X_W, MT9V03X_H, &region);

            // // 3. 在图像上标记连通域
            // mark_region(mt9v03x_image[0], MT9V03X_W, MT9V03X_H, &region);

            // 4. 在TFT180上显示处理后的图像
            // tft180_displayimage03x((const uint8 *)mt9v03x_image, 160, 128);
            // tft180_show_gray_image(0, 0, mt9v03x_image[0], MT9V03X_W, MT9V03X_H,
            //                        tft180_width_max, tft180_height_max, 0);

            // 5. 显示连通域信息
            // if(region.found)
            // {
            //     tft180_show_string(0, 0, "Found:");
            //     tft180_show_string(0, 10, "X:");
            //     tft180_show_int(20, 10, region.center_x, 3);
            //     tft180_show_string(50, 10, "Y:");
            //     tft180_show_int(70, 10, region.center_y, 3);
            //     tft180_show_string(0, 20, "Area:");
            //     tft180_show_uint(35, 20, region.area, 5);
            // }
            // else
            // {
            //     tft180_show_string(0, 0, "No target");
            // }

            // 清除完成标志
        //     mt9v03x_finish_flag = 0;
        // }

        system_delay_ms(10);
    }
}

#endif
