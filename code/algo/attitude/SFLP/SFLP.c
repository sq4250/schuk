#include "SFLP.h"
#include "imu660rc.h"
#include "device_manager.h"
#include "phys_const.h"
#include <math.h>

// SFLP 欧拉角输出（度）
static float sflp_roll  = 0.0f;
static float sflp_pitch = 0.0f;
static float sflp_yaw   = 0.0f;

void SFLP_init(void)
{
    sflp_roll  = 0.0f;
    sflp_pitch = 0.0f;
    sflp_yaw   = 0.0f;
}

void SFLP_update(imu_data_t imu_data)
{
    (void)imu_data; // SFLP 不使用软件融合的 imu_data_t

    device_handle_t *imu_dev = device_get(DEVICE_IMU);
    if (!imu_dev || !imu_dev->device) return;

    imu_obj_t *imu_obj = (imu_obj_t *)imu_dev->device;
    imu660rc_obj_t *sensor = (imu660rc_obj_t *)imu_obj->obj_data;

    // 从 FIFO 读取最新的硬件四元数
    imu_imu660rc_get_quaternion(sensor);

    float w = sensor->quaternion.w;
    float x = sensor->quaternion.x;
    float y = sensor->quaternion.y;
    float z = sensor->quaternion.z;

    // 四元数 → 欧拉角 (ZYX 旋转顺序，与 Mahony 一致)
    // roll  (绕X轴)
    sflp_roll = atan2f(w * x + y * z, 0.5f - x * x - y * y);

    // pitch (绕Y轴)
    float sinp = 2.0f * (w * y - z * x);
    if (fabsf(sinp) >= 1.0f)
        sflp_pitch = copysignf(1.5707963f, sinp);  // π/2, 万向锁保护
    else
        sflp_pitch = asinf(sinp);

    // yaw   (绕Z轴)
    sflp_yaw = atan2f(w * z + x * y, 0.5f - y * y - z * z);
}

float SFLP_get_roll(void)
{
    return sflp_roll * RAD_TO_DEG_F;  // rad → deg
}

float SFLP_get_pitch(void)
{
    return sflp_pitch * RAD_TO_DEG_F;
}

float SFLP_get_yaw(void)
{
    return sflp_yaw * RAD_TO_DEG_F;
}

// ============================================================================
// VTable Implementation
// ============================================================================
static void sflp_init_op(void) { SFLP_init(); }
static void sflp_update_op(imu_data_t data) { SFLP_update(data); }
static float sflp_get_roll_op(void) { return SFLP_get_roll(); }
static float sflp_get_pitch_op(void) { return SFLP_get_pitch(); }
static float sflp_get_yaw_op(void) { return SFLP_get_yaw(); }

static const attitude_ops_t sflp_ops = {
    .init = sflp_init_op,
    .update = sflp_update_op,
    .get_roll = sflp_get_roll_op,
    .get_pitch = sflp_get_pitch_op,
    .get_yaw = sflp_get_yaw_op
};

const attitude_ops_t* SFLP_get_ops(void) { return &sflp_ops; }

