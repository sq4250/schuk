#include "imu_driver.h"
#include "zf_device_imu660rb.h"

static uint8 init(float *as, float *gs)
{
    if (imu660rb_init() != 0) return 0;
    *as = 4098.0f;   /* ±8G */
    *gs = 14.3f;      /* ±2000dps */
    return 1;
}

static void read(int16 g[3], int16 a[3])
{
    imu660rb_get_acc();
    imu660rb_get_gyro();
    a[0] = imu660rb_acc_x;  g[0] = imu660rb_gyro_x;
    a[1] = imu660rb_acc_y;  g[1] = imu660rb_gyro_y;
    a[2] = imu660rb_acc_z;  g[2] = imu660rb_gyro_z;
}

const imu_driver_t *imu_660rb_get(void)
{
    static const imu_driver_t drv = {
        .init = init,
        .read = read,
        .quat = NULL,
    };
    return &drv;
}
