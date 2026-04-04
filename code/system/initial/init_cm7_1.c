#include "init.h"
#include "zf_device_mt9v03x.h"
#include "zf_device_tft180.h"

static void system_device_init_cm7_1(void);

void system_init_cm7_1(void)
{
    system_device_init_cm7_1();
}

static void system_device_init_cm7_1(void)
{
    // 初始化摄像头
    mt9v03x_init();
    tft180_init();
    tft180_clear();
}
