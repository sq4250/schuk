#ifndef _SYSTEM_DEVICE_MANAGER_H_
#define _SYSTEM_DEVICE_MANAGER_H_

#include "zf_common_typedef.h"
#include "device_types.h"

// 包含设备类型定义
#include "motor.h"
#include "imu.h"
#include "data_link.h" // 所有通信设备都是 data_link_t 对象
#include "tft180.h"    // TFT180 显示屏
#include "vl53l0x.h"
#include "tfmini.h"
#include "pmw3901.h"   // PMW3901 光流传感器

typedef struct
{
    motor_obj_t motor_lf;
    motor_obj_t motor_lb;
    motor_obj_t motor_rf;
    motor_obj_t motor_rb;
    imu_obj_t imu;
    data_link_t comm;       // 无线通信链路，可以接连蓝牙或 WiFi SPI
    data_link_t log_link;   // log/printf output link
    tft180_obj_t display;   // 显示屏
    vl53l0x_obj_t vl53l0x;
    tfmini_obj_t tfmini;
    pmw3901_obj_t pmw3901;  // 光流传感器
} device_manager_t;

void device_init(device_manager_t *manager);

// 获取设备句柄（统一类型，无需知道具体设备类型）
device_handle_t *device_get(device_id_t id);

#endif
