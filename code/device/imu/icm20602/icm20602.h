#ifndef _DEVICE_IMU_ICM20602_H_
#define _DEVICE_IMU_ICM20602_H_

// 取消旧库中可能存在的宏定义（必须在包含其他头文件之前）
#ifdef icm20602_acc_transition
#undef icm20602_acc_transition
#endif
#ifdef icm20602_gyro_transition
#undef icm20602_gyro_transition
#endif
#ifdef ICM20602_TIMEOUT_COUNT
#undef ICM20602_TIMEOUT_COUNT
#endif
#ifdef ICM20602_SPI_W
#undef ICM20602_SPI_W
#endif
#ifdef ICM20602_SPI_R
#undef ICM20602_SPI_R
#endif
#ifdef ICM20602_DEV_ADDR
#undef ICM20602_DEV_ADDR
#endif

#include "zf_common_typedef.h"
#include "zf_driver_spi.h"
#include "zf_driver_gpio.h"
#include "imu.h"

#define ICM20602_SPI_MODE (SPI_MODE0)
#define ICM20602_SPI_SPEED (10 * 1000 * 1000)
#define ICM20602_TIMEOUT_COUNT (0x00FF)
#define ICM20602_SPI_W (0x00)
#define ICM20602_SPI_R (0x80)
#define ICM20602_DEV_ADDR (0x69)

// ICM20602寄存器地址
#define ICM20602_WHO_AM_I (0x75)
#define ICM20602_PWR_MGMT_1 (0x6B)
#define ICM20602_PWR_MGMT_2 (0x6C)
#define ICM20602_CONFIG (0x1A)
#define ICM20602_SMPLRT_DIV (0x19)
#define ICM20602_ACCEL_CONFIG (0x1C)
#define ICM20602_ACCEL_CONFIG_2 (0x1D)
#define ICM20602_GYRO_CONFIG (0x1B)
#define ICM20602_ACCEL_XOUT_H (0x3B)
#define ICM20602_ACCEL_XOUT_L (0x3C)
#define ICM20602_ACCEL_YOUT_H (0x3D)
#define ICM20602_ACCEL_YOUT_L (0x3E)
#define ICM20602_ACCEL_ZOUT_H (0x3F)
#define ICM20602_ACCEL_ZOUT_L (0x40)
#define ICM20602_GYRO_XOUT_H (0x43)
#define ICM20602_GYRO_XOUT_L (0x44)
#define ICM20602_GYRO_YOUT_H (0x45)
#define ICM20602_GYRO_YOUT_L (0x46)
#define ICM20602_GYRO_ZOUT_H (0x47)
#define ICM20602_GYRO_ZOUT_L (0x48)

// 如果旧头文件已经被包含，使用旧的枚举定义，否则定义新的枚举
#ifndef _zf_device_icm20602_h_
typedef enum
{
    ICM20602_ACC_SAMPLE_SGN_2G,
    ICM20602_ACC_SAMPLE_SGN_4G,
    ICM20602_ACC_SAMPLE_SGN_8G,
    ICM20602_ACC_SAMPLE_SGN_16G,
} icm20602_acc_sample_config;

typedef enum
{
    ICM20602_GYRO_SAMPLE_SGN_250DPS,
    ICM20602_GYRO_SAMPLE_SGN_500DPS,
    ICM20602_GYRO_SAMPLE_SGN_1000DPS,
    ICM20602_GYRO_SAMPLE_SGN_2000DPS,
} icm20602_gyro_sample_config;
#endif

typedef struct
{
    spi_index_enum spi;
    spi_sck_pin_enum sck;
    spi_mosi_pin_enum mosi;
    spi_miso_pin_enum miso;
    gpio_pin_enum cs;
    vuint8 status; // 0: 未初始化, 1: 已初始化
    vint16 acc_x, acc_y, acc_z;
    vint16 gyro_x, gyro_y, gyro_z;
    float transition_factor[2];
} icm20602_obj_t;

#ifdef __cplusplus
extern "C"
{
#endif

    icm20602_obj_t imu_icm20602_init(spi_index_enum spi, spi_sck_pin_enum sck, spi_mosi_pin_enum mosi, spi_miso_pin_enum miso, gpio_pin_enum cs, icm20602_acc_sample_config acc_range, icm20602_gyro_sample_config gyro_range);
    void imu_icm20602_get_acc(icm20602_obj_t *imu);
    void imu_icm20602_get_gyro(icm20602_obj_t *imu);
    float imu_icm20602_acc_transition(const icm20602_obj_t *imu, vint16 acc_value);
    float imu_icm20602_gyro_transition(const icm20602_obj_t *imu, vint16 gyro_value);

#ifdef __cplusplus
}
#endif
const imu_ops_t* icm20602_get_ops(void);

#endif

