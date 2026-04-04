#include "SFLP.h"
#include "imu660rc.h"
#include "device_manager.h"


void SFLP_init(void)
{
}

void SFLP_update(imu_data_t imu_data)
{
    (void)imu_data; 
    device_handle_t *imu_dev = device_get(DEVICE_IMU);
    if (!imu_dev || !imu_dev->device) return;

    imu_obj_t *imu_obj = (imu_obj_t *)imu_dev->device;
    imu660rc_obj_t *sensor = (imu660rc_obj_t *)imu_obj->obj_data;

    // 获取最新硬件四元数
    imu_imu660rc_get_quaternion(sensor);
}

static void sflp_get_quaternion_op(float *q) 
{ 
    device_handle_t *imu_dev = device_get(DEVICE_IMU);
    if (!imu_dev || !imu_dev->device) {
        q[0] = 1.0f; q[1] = 0.0f; q[2] = 0.0f; q[3] = 0.0f;
        return;
    }
    imu_obj_t *imu_obj = (imu_obj_t *)imu_dev->device;
    imu660rc_obj_t *sensor = (imu660rc_obj_t *)imu_obj->obj_data;

    q[0] = sensor->quaternion.w;
    q[1] = sensor->quaternion.x;
    q[2] = sensor->quaternion.y;
    q[3] = sensor->quaternion.z;
}

static void sflp_init_op(void) { SFLP_init(); }
static void sflp_update_op(imu_data_t data) { SFLP_update(data); }

static const attitude_ops_t sflp_ops = {
    .init = sflp_init_op,
    .update = sflp_update_op,
    .get_quaternion = sflp_get_quaternion_op
};

const attitude_ops_t* SFLP_get_ops(void) { return &sflp_ops; }
