#include "zf_common_headfile.h"
#include "core/vision/vision_pipeline.h"

int main(void) {
    clock_init(SYSTEM_CLOCK_250M);
    debug_info_init();

    tft180_init();
    mt9v03x_init();
    
    vision_pipeline_init();
    
    while (true) {
        vision_pipeline_run();
    }
}
