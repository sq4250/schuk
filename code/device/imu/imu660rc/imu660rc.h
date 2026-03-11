#ifndef _DEVICE_IMU_IMU660RC_H_
#define _DEVICE_IMU_IMU660RC_H_

// 取消旧库中可能存在的宏定义（必须在包含其他头文件之前）
#ifdef IMU660RC_TIMEOUT_COUNT
#undef IMU660RC_TIMEOUT_COUNT
#endif
#ifdef IMU660RC_SPI_W
#undef IMU660RC_SPI_W
#endif
#ifdef IMU660RC_SPI_R
#undef IMU660RC_SPI_R
#endif
#ifdef IMU660RC_DEV_ADDR
#undef IMU660RC_DEV_ADDR
#endif
#ifdef IMU660RC_WHO_AM_I
#undef IMU660RC_WHO_AM_I
#endif
#ifdef IMU660RC_CTRL1
#undef IMU660RC_CTRL1
#endif
#ifdef IMU660RC_CTRL2
#undef IMU660RC_CTRL2
#endif
#ifdef IMU660RC_CTRL3
#undef IMU660RC_CTRL3
#endif
#ifdef IMU660RC_CTRL6
#undef IMU660RC_CTRL6
#endif
#ifdef IMU660RC_CTRL8
#undef IMU660RC_CTRL8
#endif
#ifdef IMU660RC_OUTX_L_G
#undef IMU660RC_OUTX_L_G
#endif
#ifdef IMU660RC_OUTX_L_A
#undef IMU660RC_OUTX_L_A
#endif

#include "zf_common_typedef.h"
#include "zf_driver_spi.h"
#include "zf_driver_gpio.h"
#include "imu.h"

// ============================================================================
// SPI 配置
// ============================================================================
#define IMU660RC_SPI_MODE            (SPI_MODE0)
#define IMU660RC_SPI_SPEED           (10 * 1000 * 1000)
#define IMU660RC_TIMEOUT_COUNT       (0x00FF)
#define IMU660RC_SPI_W               (0x00)
#define IMU660RC_SPI_R               (0x80)
#define IMU660RC_DEV_ADDR            (0x6B)

// ============================================================================
// LSM6DSV16X 寄存器地址
// ============================================================================
#define IMU660RC_FUNC_CFG_ACCESS     (0x01)  // 嵌入式功能寄存器访问控制
#define IMU660RC_FIFO_CTRL3          (0x09)  // FIFO BDR 配置
#define IMU660RC_FIFO_CTRL4          (0x0A)  // FIFO 模式配置
#define IMU660RC_INT1_CTRL           (0x0D)  // 中断1控制
#define IMU660RC_WHO_AM_I            (0x0F)  // 设备ID = 0x70
#define IMU660RC_CTRL1               (0x10)  // 加速度计 ODR + 工作模式
#define IMU660RC_CTRL2               (0x11)  // 陀螺仪 ODR + 工作模式
#define IMU660RC_CTRL3               (0x12)  // BDU, IF_INC, SW_RESET
#define IMU660RC_CTRL4               (0x13)  // 嵌入功能/中断相关控制
#define IMU660RC_CTRL6               (0x15)  // 陀螺仪满量程 FS_G
#define IMU660RC_CTRL7               (0x16)  // Gyro LPF1
#define IMU660RC_CTRL8               (0x17)  // 加速度计满量程 FS_XL
#define IMU660RC_CTRL9               (0x18)  // Acc LPF2
#define IMU660RC_FIFO_STATUS1        (0x1B)  // FIFO 状态（数据量低字节）
#define IMU660RC_FIFO_STATUS2        (0x1C)  // FIFO 状态（数据量高字节）
#define IMU660RC_OUTX_L_G            (0x22)  // 陀螺仪数据输出起始
#define IMU660RC_OUTX_L_A            (0x28)  // 加速度计数据输出起始
#define IMU660RC_FIFO_DATA_OUT_TAG   (0x78)  // FIFO 数据标签
#define IMU660RC_FIFO_DATA_OUT_X_L   (0x79)  // FIFO 数据输出起始

// 嵌入式功能寄存器（需先开启 FUNC_CFG_ACCESS）
#define IMU660RC_EMB_FUNC_EN_A       (0x04)  // SFLP_GAME_EN (bit2)
#define IMU660RC_EMB_FUNC_FIFO_EN_A  (0x44)  // SFLP_GAME_FIFO_EN (bit0)
#define IMU660RC_EMB_FUNC_INIT_A     (0x66)  // SFLP_GAME_INIT (bit1)
#define IMU660RC_SFLP_ODR            (0x5E)  // SFLP 输出速率
#define IMU660RC_EMB_FUNC_CFG        (0x63)  // 嵌入功能配置

// FIFO TAG 标识
#define IMU660RC_FIFO_TAG_GYRO       (0x01)
#define IMU660RC_FIFO_TAG_ACC        (0x02)
#define IMU660RC_FIFO_TAG_GAME_RV    (0x13)  // 游戏旋转向量（四元数）
#define IMU660RC_FIFO_TAG_GRAVITY    (0x17)  // 重力向量
#define IMU660RC_FIFO_TAG_GYRO_BIAS  (0x16)  // 陀螺仪偏置

// ============================================================================
// 枚举定义
// ============================================================================
typedef enum
{
    IMU660RC_ACC_SAMPLE_SGN_2G,
    IMU660RC_ACC_SAMPLE_SGN_4G,
    IMU660RC_ACC_SAMPLE_SGN_8G,
    IMU660RC_ACC_SAMPLE_SGN_16G,
} imu660rc_acc_sample_config;

typedef enum
{
    IMU660RC_GYRO_SAMPLE_SGN_125DPS,
    IMU660RC_GYRO_SAMPLE_SGN_250DPS,
    IMU660RC_GYRO_SAMPLE_SGN_500DPS,
    IMU660RC_GYRO_SAMPLE_SGN_1000DPS,
    IMU660RC_GYRO_SAMPLE_SGN_2000DPS,
    IMU660RC_GYRO_SAMPLE_SGN_4000DPS,
} imu660rc_gyro_sample_config;

typedef enum
{
    IMU660RC_QUATERNION_15HZ,
    IMU660RC_QUATERNION_30HZ,
    IMU660RC_QUATERNION_60HZ,
    IMU660RC_QUATERNION_120HZ,
    IMU660RC_QUATERNION_240HZ,
    IMU660RC_QUATERNION_480HZ,
    IMU660RC_QUATERNION_DISABLE,
} imu660rc_quaternion_rate_config;

typedef struct
{
    imu660rc_acc_sample_config acc_range;
    imu660rc_gyro_sample_config gyro_range;
    imu660rc_quaternion_rate_config quaternion_rate;
    vuint8 gyro_lpf1_enable;
    vuint8 acc_lpf2_enable;
    vuint8 ctrl4_value;
    vuint8 emb_func_cfg_value;
} imu660rc_config_t;

// ============================================================================
// 数据结构
// ============================================================================

// 四元数结构体
typedef struct
{
    float w, x, y, z;
} imu660rc_quaternion_t;

// IMU660RC 对象
typedef struct
{
    spi_index_enum spi;
    spi_sck_pin_enum sck;
    spi_mosi_pin_enum mosi;
    spi_miso_pin_enum miso;
    gpio_pin_enum cs;
    vuint8 status;                    // 0: 未初始化, 1: 已初始化
    vint16 acc_x, acc_y, acc_z;       // 加速度原始值
    vint16 gyro_x, gyro_y, gyro_z;   // 角速度原始值
    float transition_factor[2];       // [0]=加速度, [1]=角速度 灵敏度因子 (LSB/物理单位)
    imu660rc_quaternion_t quaternion; // SFLP 四元数输出
    imu660rc_config_t config;
} imu660rc_obj_t;

// ============================================================================
// 函数声明
// ============================================================================
#ifdef __cplusplus
extern "C"
{
#endif

    imu660rc_obj_t imu_imu660rc_init(spi_index_enum spi, spi_sck_pin_enum sck, spi_mosi_pin_enum mosi, spi_miso_pin_enum miso, gpio_pin_enum cs, imu660rc_acc_sample_config acc_range, imu660rc_gyro_sample_config gyro_range);
    imu660rc_obj_t imu_imu660rc_init_with_config(spi_index_enum spi, spi_sck_pin_enum sck, spi_mosi_pin_enum mosi, spi_miso_pin_enum miso, gpio_pin_enum cs, const imu660rc_config_t *config);
    void imu_imu660rc_get_acc(imu660rc_obj_t *imu);
    void imu_imu660rc_get_gyro(imu660rc_obj_t *imu);
    void imu_imu660rc_get_quaternion(imu660rc_obj_t *imu);
    float imu_imu660rc_acc_transition(const imu660rc_obj_t *imu, vint16 acc_value);
    float imu_imu660rc_gyro_transition(const imu660rc_obj_t *imu, vint16 gyro_value);
    void imu660rc_get_default_config(imu660rc_config_t *config);
    void imu660rc_set_default_config(const imu660rc_config_t *config);

#ifdef __cplusplus
}
#endif

const imu_ops_t* imu660rc_get_ops(void);

#endif
