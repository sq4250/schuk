#include "zf_common_headfile.h"
#include "upper_comm.h"
#include "car_comm.h"
#include "init.h"
#include "device_manager.h"
#include "spl06.h"
#include "rotate_comp.h"

int main(void)
{
    clock_init(SYSTEM_CLOCK_250M);

    system_init_cm7_0();

    
    SYS_LOGI("CM7_0", "init done");

    while (true)
    {
        upper_comm_service_all();
        car_comm_service_all();

        // printf("%f,%f\n", rotate_comp_get_y(), rotate_comp_get_x());
        target_point_update();
        system_delay_ms(30);
    }
}
