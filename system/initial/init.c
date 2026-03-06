#include "init.h"
#include "attitude.h"
#include "device_manager.h"
#include "imu.h"
#include "imu660rc.h"
#include "motor.h"
#include "test.h"
#include "wifi_spi.h"  // 或换成 bluetooth_ch9141.h，二者接口完全相同
#include "zf_driver_pit.h"

#include "printf_redirect.h"
#include "zf_common_debug.h"
#include "uart_link.h"

stp23l_obj_t stp23l;
motor_obj_t lf, lb, rf, rb;
beep_obj_t beep;

void system_init(void) {
    // device_manager_t manager = {
    //     .motor_lf = motor_init(ATOM1_CH5_P02_5, 50, 500, 800),
    //     .motor_lb = motor_init(ATOM1_CH1_P21_3, 50, 500, 800),
    //     .motor_rf = motor_init(ATOM1_CH7_P02_7, 50, 500, 800),
    //     .motor_rb = motor_init(ATOM1_CH3_P21_5, 50, 500, 800),
    //     .imu = imu_init(imu660rc_get_ops(), SPI_0, SPI0_SCLK_P20_11,
    //     SPI0_MOSI_P20_14, SPI0_MISO_P20_12, P20_13),
    //     // .comm = wifi_spi_init(SPI_3, 30*1000*1000,
    //     //                       SPI3_SCLK_P22_3, SPI3_MOSI_P22_0,
    //     SPI3_MISO_P22_1,
    //     //                       P22_2, P15_8, P23_1),
    //     .debug_uart = uart_link_init(UART_0, 115200, UART0_TX_P14_0,
    //     UART0_RX_P14_1), .display = tft180_init(SPI_2, SPI2_SCLK_P15_3,
    //     SPI2_MOSI_P15_5, SPI2_MISO_P15_4,
    //                            P15_0, P15_2, P15_1, P15_4),
    // };

    // device_init(&manager);

    // // attitude_init(ATTITUDE_EKF);

    // // pit_ms_init(CCU60_CH0, 5); // 控制中断 1ms
    // // pit_ms_init(CCU60_CH1, 1); // 姿态解算中断 1ms
    // // pit_ms_init(CCU61_CH0, 100);
    // // test_system();

    // // 初始化调试及日志重定向（从设备管理器中自动拉取端口）
    // debug_init();

    // // 绑定标准流：让 printf 也走向 debug 链路，也可以选择绑到其它链路
    // (manager.comm) device_handle_t *debug_handle =
    // device_get(DEVICE_DEBUG_UART); if (debug_handle && debug_handle->device)
    // {
    //     printf_redirect_bind((data_link_t *)debug_handle->device);
    // }
}
