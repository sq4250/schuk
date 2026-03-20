#include "init.h"
#include "attitude.h"
#include "device_manager.h"
#include "imu.h"
#include "imu660ra.h"
#include "vl53l0x.h"
#include "zf_driver_pit.h"
#include "algo/zvel_esti/zvel_esti.h"

static device_manager_t g_cm7_1_manager;

static void system_device_init_cm7_1(void);
static void system_algo_init_cm7_1(void);
static void system_pit_init_cm7_1(void);

void system_init_cm7_1(void)
{
    system_device_init_cm7_1();
    // system_algo_init_cm7_1();
    // system_pit_init_cm7_1();
}

static void system_device_init_cm7_1(void)
{
    // g_cm7_1_manager.imu = imu_init(imu660ra_get_ops(), SPI_1,
    //                                SPI1_CLK_P12_2, SPI1_MOSI_P12_1,
    //                                SPI1_MISO_P12_0, P12_3);
    // imu_set_orientation(&g_cm7_1_manager.imu, IMU_AXIS_Y_POS, IMU_AXIS_Z_POS);

    // g_cm7_1_manager.vl53l0x = vl53l0x_init(P19_0, P19_1, P19_2);

    device_init(&g_cm7_1_manager);
}

static void system_algo_init_cm7_1(void)
{
    attitude_init(ATTITUDE_EKF);
    attitude_cal();
    vl53l0x_update(device_get(DEVICE_VL53L0X));
    // Three-state position-velocity-bias model with TOF position update.
    // Previous 5 ms trial params with stronger TOF velocity correction:
    // zvel_esti_init(8.0f, 0.10f, 10.0f, 0.005f, 0.02f);
    // 2 ms prediction trial params: keep the feel responsive, but soften jitter.
    zvel_esti_init(4.0f, 0.05f, 10.0f, 0.002f, 0.02f);
    // More aggressive 2 ms alternative:
    // zvel_esti_init(5.0f, 0.06f, 9.0f, 0.002f, 0.02f);

}

static void system_pit_init_cm7_1(void)
{
    pit_ms_init(PIT_CH0, 1);
    pit_ms_init(PIT_CH2, 20);
    pit_ms_init(PIT_CH10, 2);
}
