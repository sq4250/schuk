#ifndef _DEVICE_IMU_IMU963RA_H_
#define _DEVICE_IMU_IMU963RA_H_

// 取消旧库中可能存在的宏定义（必须在包含其他头文件之前）
#ifdef imu963ra_acc_transition
#undef imu963ra_acc_transition
#endif
#ifdef imu963ra_gyro_transition
#undef imu963ra_gyro_transition
#endif
#ifdef imu963ra_mag_transition
#undef imu963ra_mag_transition
#endif
#ifdef IMU963RA_TIMEOUT_COUNT
#undef IMU963RA_TIMEOUT_COUNT
#endif
#ifdef IMU963RA_SPI_W
#undef IMU963RA_SPI_W
#endif
#ifdef IMU963RA_SPI_R
#undef IMU963RA_SPI_R
#endif
#ifdef IMU963RA_DEV_ADDR
#undef IMU963RA_DEV_ADDR
#endif

#include "zf_common_typedef.h"
#include "zf_driver_spi.h"
#include "zf_driver_gpio.h"
#include "imu.h"

#define IMU963RA_SPI_MODE (SPI_MODE0)
#define IMU963RA_SPI_SPEED (10 * 1000 * 1000)
#define IMU963RA_TIMEOUT_COUNT (0x00FF)
#define IMU963RA_SPI_W (0x00)
#define IMU963RA_SPI_R (0x80)
#define IMU963RA_DEV_ADDR (0x6B)

// IMU963RA寄存器地址
#define IMU963RA_FUNC_CFG_ACCESS (0x01)
#define IMU963RA_INT1_CTRL (0x0D)
#define IMU963RA_WHO_AM_I (0x0F)
#define IMU963RA_CTRL1_XL (0x10)
#define IMU963RA_CTRL2_G (0x11)
#define IMU963RA_CTRL3_C (0x12)
#define IMU963RA_CTRL4_C (0x13)
#define IMU963RA_CTRL5_C (0x14)
#define IMU963RA_CTRL6_C (0x15)
#define IMU963RA_CTRL7_G (0x16)
#define IMU963RA_CTRL9_XL (0x18)
#define IMU963RA_OUTX_L_G (0x22)
#define IMU963RA_OUTX_L_A (0x28)
#define IMU963RA_SENSOR_HUB_1 (0x02)
#define IMU963RA_MASTER_CONFIG (0x14)
#define IMU963RA_SLV0_ADD (0x15)
#define IMU963RA_SLV0_SUBADD (0x16)
#define IMU963RA_SLV0_CONFIG (0x17)
#define IMU963RA_DATAWRITE_SLV0 (0x21)
#define IMU963RA_STATUS_MASTER (0x22)
#define IMU963RA_MAG_ADDR (0x0D)
#define IMU963RA_MAG_OUTX_L (0x00)
#define IMU963RA_MAG_CONTROL1 (0x09)
#define IMU963RA_MAG_CONTROL2 (0x0A)
#define IMU963RA_MAG_FBR (0x0B)
#define IMU963RA_MAG_CHIP_ID (0x0D)

// 如果旧头文件已经被包含，使用旧的枚举定义，否则定义新的枚举
#ifndef _zf_device_imu963ra_h_
typedef enum
{
    IMU963RA_ACC_SAMPLE_SGN_2G,
    IMU963RA_ACC_SAMPLE_SGN_4G,
    IMU963RA_ACC_SAMPLE_SGN_8G,
    IMU963RA_ACC_SAMPLE_SGN_16G,
} imu963ra_acc_sample_config;

typedef enum
{
    IMU963RA_GYRO_SAMPLE_SGN_125DPS,
    IMU963RA_GYRO_SAMPLE_SGN_250DPS,
    IMU963RA_GYRO_SAMPLE_SGN_500DPS,
    IMU963RA_GYRO_SAMPLE_SGN_1000DPS,
    IMU963RA_GYRO_SAMPLE_SGN_2000DPS,
    IMU963RA_GYRO_SAMPLE_SGN_4000DPS,
} imu963ra_gyro_sample_config;

typedef enum
{
    IMU963RA_MAG_SAMPLE_2G,
    IMU963RA_MAG_SAMPLE_8G,
} imu963ra_mag_sample_config;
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
    vint16 mag_x, mag_y, mag_z;
    float transition_factor[3];
} imu963ra_obj_t;

#ifdef __cplusplus
extern "C"
{
#endif

    imu963ra_obj_t imu_imu963ra_init(spi_index_enum spi, spi_sck_pin_enum sck, spi_mosi_pin_enum mosi, spi_miso_pin_enum miso, gpio_pin_enum cs, imu963ra_acc_sample_config acc_range, imu963ra_gyro_sample_config gyro_range, imu963ra_mag_sample_config mag_range);
    void imu_imu963ra_get_acc(imu963ra_obj_t *imu);
    void imu_imu963ra_get_gyro(imu963ra_obj_t *imu);
    void imu_imu963ra_get_mag(imu963ra_obj_t *imu);
    float imu_imu963ra_acc_transition(const imu963ra_obj_t *imu, vint16 acc_value);
    float imu_imu963ra_gyro_transition(const imu963ra_obj_t *imu, vint16 gyro_value);
    float imu_imu963ra_mag_transition(const imu963ra_obj_t *imu, vint16 mag_value);

#ifdef __cplusplus
}
#endif

const imu_ops_t* imu963ra_get_ops(void);

#endif

