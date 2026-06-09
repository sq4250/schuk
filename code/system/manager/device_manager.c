#include "device_manager.h"
#include "motor.h"
#include "imu.h"

static device_manager_t *s_manager = NULL;
static device_handle_t handles[DEVICE_COUNT];

// ========== 设备管理器实现 ==========

void device_init(device_manager_t *manager_ptr)
{
    if (NULL == manager_ptr)
    {
        return;
    }

    s_manager = manager_ptr;

    // 初始化时静态绑定设备句柄，实现提取时 O(1) 纯数组索引性能
    handles[DEVICE_MOTOR_LF].device = &s_manager->motor_lf;
    handles[DEVICE_MOTOR_LF].type = DEVICE_MOTOR_LF;

    handles[DEVICE_MOTOR_LB].device = &s_manager->motor_lb;
    handles[DEVICE_MOTOR_LB].type = DEVICE_MOTOR_LB;

    handles[DEVICE_MOTOR_RF].device = &s_manager->motor_rf;
    handles[DEVICE_MOTOR_RF].type = DEVICE_MOTOR_RF;

    handles[DEVICE_MOTOR_RB].device = &s_manager->motor_rb;
    handles[DEVICE_MOTOR_RB].type = DEVICE_MOTOR_RB;

    handles[DEVICE_IMU].device = &s_manager->imu;
    handles[DEVICE_IMU].type = DEVICE_IMU;

    handles[DEVICE_COMM].device = &s_manager->comm;
    handles[DEVICE_COMM].type = DEVICE_COMM;

    handles[DEVICE_LOG_LINK].device = &s_manager->log_link;
    handles[DEVICE_LOG_LINK].type = DEVICE_LOG_LINK;

    handles[DEVICE_VL53L0X].device = &s_manager->vl53l0x;
    handles[DEVICE_VL53L0X].type = DEVICE_VL53L0X;

    handles[DEVICE_TFMINI].device = &s_manager->tfmini;
    handles[DEVICE_TFMINI].type = DEVICE_TFMINI;

    handles[DEVICE_SPL06].device = &s_manager->spl06;
    handles[DEVICE_SPL06].type = DEVICE_SPL06;

    handles[DEVICE_PMW3901].device = &s_manager->pmw3901;
    handles[DEVICE_PMW3901].type = DEVICE_PMW3901;

    handles[DEVICE_STP23L].device = &s_manager->stp23l;
    handles[DEVICE_STP23L].type = DEVICE_STP23L;

    data_link_attach(&s_manager->comm);
    data_link_attach(&s_manager->log_link);
}

// 获取设备句柄（统一类型，无需知道具体设备类型）
device_handle_t *device_get(device_id_t id)
{
    // 检查ID有效性
    if (id >= DEVICE_COUNT)
    {
        return NULL;
    }

    return &handles[id];
}
