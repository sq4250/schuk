#ifndef _DEVICE_IMU_H_
#define _DEVICE_IMU_H_

#include "zf_common_typedef.h"
#include "zf_driver_spi.h"
#include "zf_driver_gpio.h"
#include "device_types.h"

#include "zf_common_typedef.h"
#include "zf_driver_spi.h"
#include "zf_driver_gpio.h"
#include "device_types.h"

#define IMU_GYROSCOPE_THRESHOLD 5

typedef struct
{
    float accel_x, accel_y, accel_z; // 加速度 (m/s²)
    float gyro_x, gyro_y, gyro_z;    // 角速度 (°/s)
} imu_data_t;

typedef enum {
    IMU_AXIS_X_POS, IMU_AXIS_X_NEG,
    IMU_AXIS_Y_POS, IMU_AXIS_Y_NEG,
    IMU_AXIS_Z_POS, IMU_AXIS_Z_NEG
} imu_axis_enum;

// 具体传感器的操作接口 (VTable)
typedef struct {
    void (*init)(void *obj, spi_index_enum spi, spi_sck_pin_enum sck, spi_mosi_pin_enum mosi, spi_miso_pin_enum miso, gpio_pin_enum cs);
    void (*get_acc_gyro)(void *obj, float *acc, float *gyro);
    vuint8 (*get_status)(void *obj);
} imu_ops_t;

// IMU对象结构体
typedef struct
{
    vuint8 status;
    uint64_t obj_data[16]; // 预留128字节空间用于存放具体传感器对象(例如imu660ra_obj_t)，使用uint64_t保证8字节对齐
    const imu_ops_t *ops;  // 操作函数表
    float rot_matrix[3][3]; // 物理安装旋转矩阵
    float gyro_offset[3];  // 陀螺仪偏移量
} imu_obj_t;

#ifdef __cplusplus
extern "C"
{
#endif

    // 初始化IMU，返回IMU对象
    imu_obj_t imu_init(const imu_ops_t *ops, spi_index_enum spi, spi_sck_pin_enum sck, spi_mosi_pin_enum mosi, spi_miso_pin_enum miso, gpio_pin_enum cs);

    // 获取IMU数据
    imu_data_t imu_get_data(device_handle_t *handle);

    // 去除偏移量
    void imu_remove_offset(device_handle_t *handle, imu_data_t *data);

    // 初始化偏移量
    void imu_init_offset(device_handle_t *handle);

    // 设置IMU安装方向，以内部映射到标准系 (X正前, Y正左, Z正上)
    void imu_set_orientation(device_handle_t *handle, imu_axis_enum forward_axis, imu_axis_enum up_axis);

#ifdef __cplusplus
}
#endif

#endif
