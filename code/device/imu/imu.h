#ifndef _DEVICE_IMU_H_
#define _DEVICE_IMU_H_

#include "zf_common_typedef.h"
#include "zf_driver_spi.h"
#include "zf_driver_gpio.h"
#include "device_types.h"

// 包含各个IMU驱动头文件
#include "icm42688/icm42688.h"
#include "imu660ra/imu660ra.h"
#include "imu660rb/imu660rb.h"
#include "imu963ra/imu963ra.h"
#include "icm20602/icm20602.h"

#define IMU_GYROSCOPE_THRESHOLD 5

typedef enum
{
    IMU_DEVICE_660RA,
    IMU_DEVICE_660RB,
    IMU_DEVICE_963RA,
    IMU_DEVICE_ADIS16505,
    IMU_DEVICE_ICM42688,
    IMU_DEVICE_ICM20602,
} imu_device_enum;

typedef struct
{
    float accel_x, accel_y, accel_z; // 加速度 (m/s²)
    float gyro_x, gyro_y, gyro_z;    // 角速度 (°/s)
} imu_data_t;

// IMU对象联合体（使用联合体来节省内存）
typedef union
{
    icm42688_obj_t icm42688;
    imu660ra_obj_t imu660ra;
    imu660rb_obj_t imu660rb;
    imu963ra_obj_t imu963ra;
    icm20602_obj_t icm20602;
} imu_obj_union_t;

// IMU对象结构体
typedef struct
{
    imu_device_enum device;
    vuint8 status;
    imu_obj_union_t obj;
    float gyro_offset[3];  // 陀螺仪偏移量
    imu_data_t tmp_data;   // 临时数据
} imu_obj_t;

#ifdef __cplusplus
extern "C"
{
#endif

    // 初始化IMU，返回IMU对象
    imu_obj_t imu_init(imu_device_enum device, spi_index_enum spi, spi_sck_pin_enum sck, spi_mosi_pin_enum mosi, spi_miso_pin_enum miso, gpio_pin_enum cs);

    // 获取IMU数据
    imu_data_t imu_get_data(device_handle_t *handle);

    // 去除偏移量
    void imu_remove_offset(device_handle_t *handle, imu_data_t *data);

    // 初始化偏移量
    void imu_init_offset(device_handle_t *handle);

    // 获取临时数据
    imu_data_t imu_get_tmp_data(device_handle_t *handle);

#ifdef __cplusplus
}
#endif

#endif
