#include "imu_driver.h"
#include "zf_device_imu660rc.h"

static uint8 init(float *as, float *gs)
{
    if (imu660rc_init(IMU660RC_QUARTERNION_DISABLE) != 0) return 0;
    *as = imu660rc_transition_factor[0];
    *gs = imu660rc_transition_factor[1];
    return 1;
}

static void read(int16 g[3], int16 a[3])
{
    imu660rc_get_acc();
    imu660rc_get_gyro();
    a[0] = imu660rc_acc_x;  g[0] = imu660rc_gyro_x;
    a[1] = imu660rc_acc_y;  g[1] = imu660rc_gyro_y;
    a[2] = imu660rc_acc_z;  g[2] = imu660rc_gyro_z;
}

const imu_driver_t *imu_660rc_get(void)
{
    static const imu_driver_t drv = {
        .init = init,
        .read = read,
        .quat = NULL,
    };
    return &drv;
}
