#ifndef _DEVICE_IMU_IMU660RB_H_
#define _DEVICE_IMU_IMU660RB_H_

// 取消旧库中可能存在的宏定义（必须在包含其他头文件之前）
#ifdef imu660rb_acc_transition
#undef imu660rb_acc_transition
#endif
#ifdef imu660rb_gyro_transition
#undef imu660rb_gyro_transition
#endif
#ifdef IMU660RB_TIMEOUT_COUNT
#undef IMU660RB_TIMEOUT_COUNT
#endif
#ifdef IMU660RB_SPI_W
#undef IMU660RB_SPI_W
#endif
#ifdef IMU660RB_SPI_R
#undef IMU660RB_SPI_R
#endif
#ifdef IMU660RB_DEV_ADDR
#undef IMU660RB_DEV_ADDR
#endif
#ifdef IMU660RB_FUNC_CFG_ACCESS
#undef IMU660RB_FUNC_CFG_ACCESS
#endif
#ifdef IMU660RB_INT1_CTRL
#undef IMU660RB_INT1_CTRL
#endif
#ifdef IMU660RB_WHO_AM_I
#undef IMU660RB_WHO_AM_I
#endif
#ifdef IMU660RB_CTRL1_XL
#undef IMU660RB_CTRL1_XL
#endif
#ifdef IMU660RB_CTRL2_G
#undef IMU660RB_CTRL2_G
#endif
#ifdef IMU660RB_CTRL3_C
#undef IMU660RB_CTRL3_C
#endif
#ifdef IMU660RB_CTRL4_C
#undef IMU660RB_CTRL4_C
#endif
#ifdef IMU660RB_CTRL5_C
#undef IMU660RB_CTRL5_C
#endif
#ifdef IMU660RB_CTRL6_C
#undef IMU660RB_CTRL6_C
#endif
#ifdef IMU660RB_CTRL7_G
#undef IMU660RB_CTRL7_G
#endif
#ifdef IMU660RB_CTRL9_XL
#undef IMU660RB_CTRL9_XL
#endif
#ifdef IMU660RB_OUTX_L_G
#undef IMU660RB_OUTX_L_G
#endif
#ifdef IMU660RB_OUTX_L_A
#undef IMU660RB_OUTX_L_A
#endif

#include "zf_common_typedef.h"
#include "zf_driver_spi.h"
#include "zf_driver_gpio.h"
#include "imu.h"

#define IMU660RB_SPI_MODE (SPI_MODE0)
#define IMU660RB_SPI_SPEED (10 * 1000 * 1000)
#define IMU660RB_TIMEOUT_COUNT (0x00FF)
#define IMU660RB_SPI_W (0x00)
#define IMU660RB_SPI_R (0x80)
#define IMU660RB_DEV_ADDR (0x6B)

// IMU660RB寄存器地址
#define IMU660RB_FUNC_CFG_ACCESS (0x01)
#define IMU660RB_INT1_CTRL (0x0D)
#define IMU660RB_WHO_AM_I (0x0F)
#define IMU660RB_CTRL1_XL (0x10)
#define IMU660RB_CTRL2_G (0x11)
#define IMU660RB_CTRL3_C (0x12)
#define IMU660RB_CTRL4_C (0x13)
#define IMU660RB_CTRL5_C (0x14)
#define IMU660RB_CTRL6_C (0x15)
#define IMU660RB_CTRL7_G (0x16)
#define IMU660RB_CTRL9_XL (0x18)
#define IMU660RB_OUTX_L_G (0x22)
#define IMU660RB_OUTX_L_A (0x28)

// 如果旧头文件已经被包含，使用旧的枚举定义，否则定义新的枚举
#ifndef _zf_device_imu660rb_h_
typedef enum
{
    IMU660RB_ACC_SAMPLE_SGN_2G,
    IMU660RB_ACC_SAMPLE_SGN_4G,
    IMU660RB_ACC_SAMPLE_SGN_8G,
    IMU660RB_ACC_SAMPLE_SGN_16G,
} imu660rb_acc_sample_config;

typedef enum
{
    IMU660RB_GYRO_SAMPLE_SGN_125DPS,
    IMU660RB_GYRO_SAMPLE_SGN_250DPS,
    IMU660RB_GYRO_SAMPLE_SGN_500DPS,
    IMU660RB_GYRO_SAMPLE_SGN_1000DPS,
    IMU660RB_GYRO_SAMPLE_SGN_2000DPS,
    IMU660RB_GYRO_SAMPLE_SGN_4000DPS,
} imu660rb_gyro_sample_config;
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
} imu660rb_obj_t;

#ifdef __cplusplus
extern "C"
{
#endif

    imu660rb_obj_t imu_imu660rb_init(spi_index_enum spi, spi_sck_pin_enum sck, spi_mosi_pin_enum mosi, spi_miso_pin_enum miso, gpio_pin_enum cs, imu660rb_acc_sample_config acc_range, imu660rb_gyro_sample_config gyro_range);
    void imu_imu660rb_get_acc(imu660rb_obj_t *imu);
    void imu_imu660rb_get_gyro(imu660rb_obj_t *imu);
    float imu_imu660rb_acc_transition(const imu660rb_obj_t *imu, vint16 acc_value);
    float imu_imu660rb_gyro_transition(const imu660rb_obj_t *imu, vint16 gyro_value);

#ifdef __cplusplus
}
#endif
const imu_ops_t* imu660rb_get_ops(void);

#endif
