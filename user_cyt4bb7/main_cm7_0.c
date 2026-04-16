#include "zf_common_headfile.h"
#include "upper_comm.h"
#include "car_comm.h"
#include "init.h"
#include "device_manager.h"
#include "pmw3901.h"
#include "marker_detection.h"
#include "rotate_comp.h"
#include "zvel_esti.h"
#include "wifi_uart.h"

// #define WIFI_SSID_TEST          "aaaa"
// #define WIFI_PASSWORD_TEST      "12345678"

uint8 wifi_uart_test_buffer[] = "this is wifi uart test buffer";
uint8 wifi_uart_get_data_buffer[256];
uint16 data_length;

int main(void)
{
    clock_init(SYSTEM_CLOCK_250M);
    system_log_init();

    system_init_cm7_0();

    SYS_LOGI("CM7_0", "init done");

    target_point_t target_point = {0};

    while (true)
    {
        upper_comm_service_all();
        // car_comm_service_all();
        car_comm_service_all();

        // if (shared_target_point_read(&target_point))
        // {
        //     uint32 now_tick = timer_get(TC_TIME2_CH0);
        //     uint32 frame_dt_tick = now_tick - last_frame_tick;
        //     float frame_dt_ms = (last_frame_tick == 0) ? 0.0f : (float)frame_dt_tick;
        //     last_frame_tick = now_tick;

        //     target_point_update();

                // printf("%.2f,%.2f,%.2f,%.2f\n",
                //        rotate_comp_get_x(),
                //        rotate_comp_get_y(),
                //        rotate_comp_get_vx(),
                //        rotate_comp_get_vy());
        // }
        // printf("%f,%f\n", zvel_esti_read(), zvel_esti_read_position());
        // 修改调用频率为20ms
        // data_length = (uint16)wifi_uart_send_buffer(wifi_uart_test_buffer, sizeof(wifi_uart_test_buffer));
        // if(!data_length)
        // {
        //     printf("\r\n send success.");
        // }
        // else
        // {
        //     printf("\r\n %d bytes data send failed.", data_length);
        // }
    }
}