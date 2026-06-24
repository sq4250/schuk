#include "hal_imu.h"

/* ── 内部单例 ── */
typedef struct {
    const imu_driver_t *drv;
    float acc_fac, gyro_fac;
    uint8 ok;
} imu_obj_t;

static imu_obj_t s_imu;

static imu_obj_t imu_init(const imu_driver_t *drv)
{
    imu_obj_t imu = {0};
    float a_s, g_s;
    if (!drv || !drv->init) return imu;
    imu.drv = drv;
    if (!drv->init(&a_s, &g_s)) return imu;
    imu.acc_fac  = 1.0f / a_s;
    imu.gyro_fac = 1.0f / g_s;
    imu.ok = 1;
    return imu;
}

/* ═══════════════════════════════════════════════════════
 *  公开 API
 * ═══════════════════════════════════════════════════════ */

void hal_imu_init(imu_model_t model)
{
    s_imu = imu_init(imu_get(model));
}

uint8 hal_imu_ok(void)
{
    return s_imu.ok;
}

uint8 hal_imu_has_quat(void)
{
    return s_imu.ok && s_imu.drv->quat != NULL;
}

imu_data_t hal_imu_read(void)
{
    imu_data_t d = {0};
    if (!s_imu.ok || !s_imu.drv->read) return d;

    int16 raw[6];
    s_imu.drv->read(&raw[0], &raw[3]);

    d.gyro_x  = (float)raw[0] * s_imu.gyro_fac;
    d.gyro_y  = (float)raw[1] * s_imu.gyro_fac;
    d.gyro_z  = (float)raw[2] * s_imu.gyro_fac;
    d.accel_x = (float)raw[3] * s_imu.acc_fac;
    d.accel_y = (float)raw[4] * s_imu.acc_fac;
    d.accel_z = (float)raw[5] * s_imu.acc_fac;
    d.ok = 1;
    return d;
}

uint8 hal_imu_read_quat(quat_t *q)
{
    if (!s_imu.ok || !s_imu.drv->quat || !q) return 0;
    s_imu.drv->quat(q);
    return 1;
}
