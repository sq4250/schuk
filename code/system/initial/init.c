#include "init.h"
#include "zf_driver_pit.h"
#include "test.h"
#include "attitude.h"
#include "device_manager.h"
#include "motor.h"
#include "imu.h"
#include "imu660ra.h"
#include "wifi_spi.h"     // 或换成 bluetooth_ch9141.h，二者接口完全相同

stp23l_obj_t stp23l;
motor_obj_t lf, lb, rf, rb;
beep_obj_t beep;


void system_init(void)
{
    device_manager_t manager = {
        .motor_lf = motor_init(ATOM1_CH5_P02_5, 50, 500, 800),
        .motor_lb = motor_init(ATOM1_CH1_P21_3, 50, 500, 800),
        .motor_rf = motor_init(ATOM1_CH7_P02_7, 50, 500, 800),
        .motor_rb = motor_init(ATOM1_CH3_P21_5, 50, 500, 800),
        .imu  = imu_init(imu660ra_get_ops(), SPI_0, SPI0_SCLK_P20_11, SPI0_MOSI_P20_14, SPI0_MISO_P20_12, P20_13),
        .comm = wifi_spi_init(SPI_3, 30*1000*1000,
                              SPI3_SCLK_P22_3, SPI3_MOSI_P22_0, SPI3_MISO_P22_1,
                              P22_2, P15_8, P23_1),
    };

    device_init(&manager);

    attitude_init(ATTITUDE_EKF);

    pit_ms_init(CCU60_CH0, 5); // 控制中断 1ms
    pit_ms_init(CCU60_CH1, 1); // 姿态解算中断 1ms
    pit_ms_init(CCU61_CH0, 100);
    // test_system();
}