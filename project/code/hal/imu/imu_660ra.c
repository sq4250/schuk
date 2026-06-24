#include "imu_driver.h"
#include "zf_device_imu660ra.h"

static uint8 init(float *as, float *gs)
{
    if (imu660ra_init() != 0) return 0;
    *as = imu660ra_transition_factor[0];
    *gs = imu660ra_transition_factor[1];
    return 1;
}

static void read(int16 g[3], int16 a[3])
{
    imu660ra_get_acc();
    imu660ra_get_gyro();
    a[0] = imu660ra_acc_x;  g[0] = imu660ra_gyro_x;
    a[1] = imu660ra_acc_y;  g[1] = imu660ra_gyro_y;
    a[2] = imu660ra_acc_z;  g[2] = imu660ra_gyro_z;
}

const imu_driver_t *imu_660ra_get(void)
{
    static const imu_driver_t drv = {
        .init = init,
        .read = read,
        .quat = NULL,
    };
    return &drv;
}
