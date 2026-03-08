#ifndef _DEVICE_IMU_IMU660RA_H_
#define _DEVICE_IMU_IMU660RA_H_

// 取消旧库中可能存在的宏定义（必须在包含其他头文件之前）
#ifdef imu660ra_acc_transition
#undef imu660ra_acc_transition
#endif
#ifdef imu660ra_gyro_transition
#undef imu660ra_gyro_transition
#endif
#ifdef IMU660RA_TIMEOUT_COUNT
#undef IMU660RA_TIMEOUT_COUNT
#endif
#ifdef IMU660RA_SPI_W
#undef IMU660RA_SPI_W
#endif
#ifdef IMU660RA_SPI_R
#undef IMU660RA_SPI_R
#endif
#ifdef IMU660RA_DEV_ADDR
#undef IMU660RA_DEV_ADDR
#endif
#ifdef IMU660RA_CHIP_ID
#undef IMU660RA_CHIP_ID
#endif
#ifdef IMU660RA_PWR_CONF
#undef IMU660RA_PWR_CONF
#endif
#ifdef IMU660RA_PWR_CTRL
#undef IMU660RA_PWR_CTRL
#endif
#ifdef IMU660RA_INIT_CTRL
#undef IMU660RA_INIT_CTRL
#endif
#ifdef IMU660RA_INIT_DATA
#undef IMU660RA_INIT_DATA
#endif
#ifdef IMU660RA_INT_STA
#undef IMU660RA_INT_STA
#endif
#ifdef IMU660RA_ACC_ADDRESS
#undef IMU660RA_ACC_ADDRESS
#endif
#ifdef IMU660RA_GYRO_ADDRESS
#undef IMU660RA_GYRO_ADDRESS
#endif
#ifdef IMU660RA_ACC_CONF
#undef IMU660RA_ACC_CONF
#endif
#ifdef IMU660RA_ACC_RANGE
#undef IMU660RA_ACC_RANGE
#endif
#ifdef IMU660RA_GYR_CONF
#undef IMU660RA_GYR_CONF
#endif
#ifdef IMU660RA_GYR_RANGE
#undef IMU660RA_GYR_RANGE
#endif

#include "zf_common_typedef.h"
#include "zf_driver_spi.h"
#include "zf_driver_gpio.h"
#include "imu.h"

#define IMU660RA_SPI_MODE (SPI_MODE0)
#define IMU660RA_SPI_SPEED (10 * 1000 * 1000)
#define IMU660RA_TIMEOUT_COUNT (0x00FF)
#define IMU660RA_SPI_W (0x00)
#define IMU660RA_SPI_R (0x80)
#define IMU660RA_DEV_ADDR (0x69)

// IMU660RA寄存器地址
#define IMU660RA_CHIP_ID (0x00)
#define IMU660RA_PWR_CONF (0x7C)
#define IMU660RA_PWR_CTRL (0x7D)
#define IMU660RA_INIT_CTRL (0x59)
#define IMU660RA_INIT_DATA (0x5E)
#define IMU660RA_INT_STA (0x21)
#define IMU660RA_ACC_ADDRESS (0x0C)
#define IMU660RA_GYRO_ADDRESS (0x12)
#define IMU660RA_ACC_CONF (0x40)
#define IMU660RA_ACC_RANGE (0x41)
#define IMU660RA_GYR_CONF (0x42)
#define IMU660RA_GYR_RANGE (0x43)

// 如果旧头文件已经被包含，使用旧的枚举定义，否则定义新的枚举
#ifndef _zf_device_imu660ra_h_
typedef enum
{
    IMU660RA_ACC_SAMPLE_SGN_2G,
    IMU660RA_ACC_SAMPLE_SGN_4G,
    IMU660RA_ACC_SAMPLE_SGN_8G,
    IMU660RA_ACC_SAMPLE_SGN_16G,
} imu660ra_acc_sample_config;

typedef enum
{
    IMU660RA_GYRO_SAMPLE_SGN_125DPS,
    IMU660RA_GYRO_SAMPLE_SGN_250DPS,
    IMU660RA_GYRO_SAMPLE_SGN_500DPS,
    IMU660RA_GYRO_SAMPLE_SGN_1000DPS,
    IMU660RA_GYRO_SAMPLE_SGN_2000DPS,
} imu660ra_gyro_sample_config;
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
} imu660ra_obj_t;

#ifdef __cplusplus
extern "C"
{
#endif

    // 新接口函数（与旧接口不同，使用对象指针）
    imu660ra_obj_t imu_imu660ra_init(spi_index_enum spi, spi_sck_pin_enum sck, spi_mosi_pin_enum mosi, spi_miso_pin_enum miso, gpio_pin_enum cs, imu660ra_acc_sample_config acc_range, imu660ra_gyro_sample_config gyro_range, const vuint8 *config_file, vuint32 config_size);
    void imu_imu660ra_get_acc(imu660ra_obj_t *imu);
    void imu_imu660ra_get_gyro(imu660ra_obj_t *imu);
    float imu_imu660ra_acc_transition(const imu660ra_obj_t *imu, vint16 acc_value);
    float imu_imu660ra_gyro_transition(const imu660ra_obj_t *imu, vint16 gyro_value);

#ifdef __cplusplus
}
#endif
const imu_ops_t* imu660ra_get_ops(void);

#endif

