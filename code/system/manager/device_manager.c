#include "device_manager.h"
#include "motor.h"
#include "imu.h"

static device_manager_t manager = {0};

// ========== 设备管理器实现 ==========

void device_init(device_manager_t* manager_ptr) {
    if (manager_ptr != NULL) {
        manager = *manager_ptr;
    }
}

// 获取设备句柄（统一类型，无需知道具体设备类型）
device_handle_t *device_get(device_id_t id)
{
    static device_handle_t handles[DEVICE_COUNT] = {0};
    
    // 检查ID有效性
    if (id >= DEVICE_COUNT) {
        return NULL;
    }
    
    device_handle_t *handle = &handles[id];
    
    // 根据设备类型初始化句柄
    switch (id) {
        case DEVICE_MOTOR_LF:
            handle->device = &manager.motor_lf;
            handle->type = DEVICE_MOTOR_LF;
            break;

        case DEVICE_MOTOR_LB:
            handle->device = &manager.motor_lb;
            handle->type = DEVICE_MOTOR_LB;
            break;
            
        case DEVICE_MOTOR_RF:
            handle->device = &manager.motor_rf;
            handle->type = DEVICE_MOTOR_RF;
            break;

        case DEVICE_MOTOR_RB:
            handle->device = &manager.motor_rb;
            handle->type = DEVICE_MOTOR_RB;
            break;
            
        case DEVICE_IMU:
            handle->device = &manager.imu;
            handle->type = DEVICE_IMU;
            break;
            
        default:
            return NULL;
    }
    
    return handle;
}