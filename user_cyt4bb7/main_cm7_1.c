#include "../code/system/platform.h"

#if defined(ZF_PLATFORM_CYT4BB7) && defined(CY_CORE_CM7_1)

#include "zf_common_headfile.h"
#include "zf_device_tft180.h"
#include "zf_device_mt9v03x.h"
#include "init.h"
#include "image_process.h"
#include "shared_memory.h"
#include "marker_detection.h"
#include "attitude.h"

int main(void)
{
    clock_init(SYSTEM_CLOCK_250M);
    system_log_init();

    system_init_cm7_1();

    SYS_LOGI("CM7_1", "init done");

    detection_result_t img_result;
    euler_angle_t attitude_data;

    uint32_t counter = 0;
    while (true)
    {
        if(mt9v03x_finish_flag) {
            image_binary((uint8 *)mt9v03x_image, MT9V03X_W, MT9V03X_H, BINARY_THRESHOLD);
            img_result = marker_detect((uint8_t (*)[IMG_W])mt9v03x_image);

            shared_detection_result_write(&img_result);

            // 读取姿态数据
            if (shared_attitude_read(&attitude_data))
            {
                // 转换为以图像中心为原点的坐标系
                int16_t x = img_result.v_center_x - (IMG_W / 2);
                int16_t y = (IMG_H / 2) - img_result.v_center_y;

                // 输出结果
                printf("%d,%d,%.2f,%.2f\n", x, y, attitude_data.roll, attitude_data.pitch);
            }

            mt9v03x_finish_flag = 0;
        }
    }
}

#endif
