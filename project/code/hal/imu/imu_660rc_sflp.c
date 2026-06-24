#include "imu_driver.h"
#include "zf_device_imu660rc.h"
#include "cmsis_compiler.h"

static uint8 init(float *as, float *gs)
{
    if (imu660rc_init(IMU660RC_QUARTERNION_480HZ) != 0) return 0;
    *as = imu660rc_transition_factor[0];
    *gs = imu660rc_transition_factor[1];
    return 1;
}

static void read(int16 g[3], int16 a[3])
{
    __disable_irq();
    a[0] = imu660rc_acc_x;   g[0] = imu660rc_gyro_x;
    a[1] = imu660rc_acc_y;   g[1] = imu660rc_gyro_y;
    a[2] = imu660rc_acc_z;   g[2] = imu660rc_gyro_z;
    __enable_irq();
}

static void get_quat(quat_t *q)
{
    /* SEEKFREE 四元数布局: [X, Y, W, Z] → {w, x, y, z} */
    __disable_irq();
    q->w = imu660rc_quarternion[2];
    q->x = imu660rc_quarternion[0];
    q->y = imu660rc_quarternion[1];
    q->z = imu660rc_quarternion[3];
    __enable_irq();
}

const imu_driver_t *imu_660rc_sflp_get(void)
{
    static const imu_driver_t drv = {
        .init = init,
        .read = read,
        .quat = get_quat,
    };
    return &drv;
}
