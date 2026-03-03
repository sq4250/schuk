#ifndef _SYSTEM_DEVICE_MANAGER_H_
#define _SYSTEM_DEVICE_MANAGER_H_

#include "zf_common_typedef.h"
#include "device_types.h"

// 包含设备类型定义
#include "motor.h"
#include "imu.h"

typedef struct
{
    motor_obj_t motor_lf;
    motor_obj_t motor_lb;
    motor_obj_t motor_rf;
    motor_obj_t motor_rb;
    imu_obj_t imu;
} device_manager_t;

void device_init(device_manager_t *manager);

// 获取设备句柄（统一类型，无需知道具体设备类型）
device_handle_t *device_get(device_id_t id);

#endif