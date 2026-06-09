#ifndef _SYSTEM_DEVICE_TYPES_H_
#define _SYSTEM_DEVICE_TYPES_H_

#include "zf_common_typedef.h"

// 设备ID枚举
typedef enum
{
    DEVICE_MOTOR_LF,
    DEVICE_MOTOR_LB,
    DEVICE_MOTOR_RF,
    DEVICE_MOTOR_RB,
    DEVICE_IMU,
    DEVICE_COMM,       // 通信链路 (bluetooth / wifi_spi)
    DEVICE_LOG_LINK,   // log/printf output link
    DEVICE_DISPLAY,    // 显示设备 (tft180 / ips114 等)
    DEVICE_VL53L0X,
    DEVICE_TFMINI,
    DEVICE_SPL06,
    DEVICE_PMW3901,    // 光流传感器
    DEVICE_STP23L,     // 多点 TOF 激光雷达
    DEVICE_COUNT
} device_id_t;

// ========== 统一的设备句柄类型 ==========
// 这是一个不透明的句柄，用户不需要知道内部结构
// 所有设备都使用这个统一的类型
struct device_handle_t
{
    void *device;     // 设备对象指针
    device_id_t type; // 设备类型ID
};
typedef struct device_handle_t device_handle_t;

#endif
