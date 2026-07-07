#include "hal_imu.h"
#include "core/linalg/linalg.h"
#include "utils/phys_const.h"
#include "app/gcs_comm/gcs_comm.h"
#include "config.h"
#include <math.h>

typedef struct {
    const imu_driver_t *drv;
    float acc_fac, gyro_fac;
    float R[9];
    uint8 ok;
} imu_obj_t;

static imu_obj_t s_imu;

static imu_obj_t imu_init(const imu_driver_t *drv) {
    imu_obj_t imu = {0};
    if (!drv || !drv->init) return imu;
    imu.drv = drv;
    float a_s, g_s;
    if (!drv->init(&a_s, &g_s)) return imu;
    imu.acc_fac  = 1.0f / a_s;
    imu.gyro_fac = 1.0f / g_s;
    linalg_rot_from_euler(imu.R,
        IMU_MOUNT_ROLL_DEG  * DEG_TO_RAD_F,
        IMU_MOUNT_PITCH_DEG * DEG_TO_RAD_F,
        IMU_MOUNT_YAW_DEG   * DEG_TO_RAD_F);
    imu.ok = 1;
    return imu;
}

void hal_imu_init(imu_model_t model) { s_imu = imu_init(imu_get(model)); }

void hal_imu_sync(void) {
    if (!s_imu.ok) return;
    linalg_rot_from_euler(s_imu.R,
        gcs_param[PID_IMU_MOUNT_ROLL_DEG]  * DEG_TO_RAD_F,
        gcs_param[PID_IMU_MOUNT_PITCH_DEG] * DEG_TO_RAD_F,
        gcs_param[PID_IMU_MOUNT_YAW_DEG]   * DEG_TO_RAD_F);
}

uint8 hal_imu_ok(void)       { return s_imu.ok; }
uint8 hal_imu_has_quat(void) { return s_imu.ok && s_imu.drv->quat != NULL; }

imu_data_t hal_imu_read(void) {
    imu_data_t d = {0};
    if (!s_imu.ok || !s_imu.drv->read) return d;

    int16 raw[6];
    s_imu.drv->read(&raw[0], &raw[3]);

    float g[3] = { (float)raw[0]*s_imu.gyro_fac * DEG_TO_RAD_F,
                   (float)raw[1]*s_imu.gyro_fac * DEG_TO_RAD_F,
                   (float)raw[2]*s_imu.gyro_fac * DEG_TO_RAD_F };
    float a[3] = { (float)raw[3]*s_imu.acc_fac,
                   (float)raw[4]*s_imu.acc_fac,
                   (float)raw[5]*s_imu.acc_fac };
    float rg[3], ra[3];
    linalg_rot_apply(s_imu.R, g, rg);
    linalg_rot_apply(s_imu.R, a, ra);

    d.gyro_x = rg[0]; d.gyro_y = rg[1]; d.gyro_z = rg[2];
    d.accel_x = ra[0]; d.accel_y = ra[1]; d.accel_z = ra[2];
    d.ok = 1;
    return d;
}

uint8 hal_imu_read_quat(quat_t *q) {
    if (!s_imu.ok || !s_imu.drv->quat || !q) return 0;
    s_imu.drv->quat(q);
    return 1;
}
