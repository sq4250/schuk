#ifndef _DEVICE_IMU_ICM42688_H_
#define _DEVICE_IMU_ICM42688_H_

// 取消旧库中可能存在的宏定义（必须在包含其他头文件之前）
#ifdef icm42688_acc_transition
#undef icm42688_acc_transition
#endif
#ifdef icm42688_gyro_transition
#undef icm42688_gyro_transition
#endif
#ifdef ICM42688_TIMEOUT_COUNT
#undef ICM42688_TIMEOUT_COUNT
#endif
#ifdef ICM42688_SPI_R
#undef ICM42688_SPI_R
#endif

#include "zf_common_typedef.h"
#include "zf_driver_spi.h"
#include "zf_driver_gpio.h"
#include "imu.h"

#define ICM42688_SPI_MODE (SPI_MODE0)
#define ICM42688_SPI_SPEED (10 * 1000 * 1000)
#define ICM42688_TIMEOUT_COUNT (0x00FF)
#define ICM42688_SPI_R (0x80)

// ICM42688寄存器地址
#define ICM42688_WHO_AM_I (0x75)
#define ICM42688_PWR_MGMT0 (0x4E)
#define ICM42688_ACCEL_CONFIG0 (0x50)
#define ICM42688_GYRO_CONFIG0 (0x4F)
#define ICM42688_ACCEL_DATA_X1 (0x1F)
#define ICM42688_ACCEL_DATA_X0 (0x20)
#define ICM42688_ACCEL_DATA_Y1 (0x21)
#define ICM42688_ACCEL_DATA_Y0 (0x22)
#define ICM42688_ACCEL_DATA_Z1 (0x23)
#define ICM42688_ACCEL_DATA_Z0 (0x24)
#define ICM42688_GYRO_DATA_X1 (0x25)
#define ICM42688_GYRO_DATA_X0 (0x26)
#define ICM42688_GYRO_DATA_Y1 (0x27)
#define ICM42688_GYRO_DATA_Y0 (0x28)
#define ICM42688_GYRO_DATA_Z1 (0x29)
#define ICM42688_GYRO_DATA_Z0 (0x2A)

// 加速度计量程枚举
enum icm42688_afs
{
    ICM42688_AFS_16G,
    ICM42688_AFS_8G,
    ICM42688_AFS_4G,
    ICM42688_AFS_2G,
};

// 加速度计输出速率枚举
enum icm42688_aodr
{
    ICM42688_AODR_32000HZ,
    ICM42688_AODR_16000HZ,
    ICM42688_AODR_8000HZ,
    ICM42688_AODR_4000HZ,
    ICM42688_AODR_2000HZ,
    ICM42688_AODR_1000HZ,
    ICM42688_AODR_200HZ,
    ICM42688_AODR_100HZ,
    ICM42688_AODR_50HZ,
    ICM42688_AODR_25HZ,
    ICM42688_AODR_12_5HZ,
    ICM42688_AODR_6_25HZ,
    ICM42688_AODR_3_125HZ,
    ICM42688_AODR_1_5625HZ,
    ICM42688_AODR_500HZ,
};

// 陀螺仪量程枚举
enum icm42688_gfs
{
    ICM42688_GFS_2000DPS,
    ICM42688_GFS_1000DPS,
    ICM42688_GFS_500DPS,
    ICM42688_GFS_250DPS,
    ICM42688_GFS_125DPS,
    ICM42688_GFS_62_5DPS,
    ICM42688_GFS_31_25DPS,
    ICM42688_GFS_15_625DPS,
};

// 陀螺仪输出速率枚举
enum icm42688_godr
{
    ICM42688_GODR_32000HZ,
    ICM42688_GODR_16000HZ,
    ICM42688_GODR_8000HZ,
    ICM42688_GODR_4000HZ,
    ICM42688_GODR_2000HZ,
    ICM42688_GODR_1000HZ,
    ICM42688_GODR_200HZ,
    ICM42688_GODR_100HZ,
    ICM42688_GODR_50HZ,
    ICM42688_GODR_25HZ,
    ICM42688_GODR_12_5HZ,
    ICM42688_GODR_X0HZ,
    ICM42688_GODR_X1HZ,
    ICM42688_GODR_X2HZ,
    ICM42688_GODR_500HZ,
};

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
} icm42688_obj_t;

#ifdef __cplusplus
extern "C"
{
#endif

    icm42688_obj_t imu_icm42688_init(spi_index_enum spi, spi_sck_pin_enum sck, spi_mosi_pin_enum mosi, spi_miso_pin_enum miso, gpio_pin_enum cs, enum icm42688_afs afs, enum icm42688_aodr aodr, enum icm42688_gfs gfs, enum icm42688_godr godr);
    void imu_icm42688_get_acc(icm42688_obj_t *imu);
    void imu_icm42688_get_gyro(icm42688_obj_t *imu);
    float imu_icm42688_acc_transition(const icm42688_obj_t *imu, vint16 acc_value);
    float imu_icm42688_gyro_transition(const icm42688_obj_t *imu, vint16 gyro_value);

#ifdef __cplusplus
}
#endif
const imu_ops_t* icm42688_get_ops(void);

#endif

