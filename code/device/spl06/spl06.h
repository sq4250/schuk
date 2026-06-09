#ifndef _DEVICE_SPL06_H_
#define _DEVICE_SPL06_H_

#include "device_types.h"
#include "zf_common_typedef.h"
#include "zf_driver_soft_iic.h"

#define SPL06_IIC_ADDR                     0x77
#define SPL06_DEFAULT_IIC_DELAY            10U
#define SPL06_POWER_ON_DELAY_MS            500U

#define SPL06_REG_PSR_B2                   0x00
#define SPL06_REG_PSR_B1                   0x01
#define SPL06_REG_PSR_B0                   0x02
#define SPL06_REG_TMP_B2                   0x03
#define SPL06_REG_TMP_B1                   0x04
#define SPL06_REG_TMP_B0                   0x05
#define SPL06_REG_PRS_CFG                  0x06
#define SPL06_REG_TMP_CFG                  0x07
#define SPL06_REG_MEAS_CFG                 0x08
#define SPL06_REG_CFG_REG                  0x09
#define SPL06_REG_INT_STS                  0x0A
#define SPL06_REG_FIFO_STS                 0x0B
#define SPL06_REG_RESET                    0x0C
#define SPL06_REG_ID                       0x0D
#define SPL06_REG_COEF_START               0x10

/* ── 气压: 测量速率 ── */
#define SPL06_PM_RATE_1                    (0U << 4)
#define SPL06_PM_RATE_2                    (1U << 4)
#define SPL06_PM_RATE_4                    (2U << 4)
#define SPL06_PM_RATE_8                    (3U << 4)
#define SPL06_PM_RATE_16                   (4U << 4)
#define SPL06_PM_RATE_32                   (5U << 4)
#define SPL06_PM_RATE_64                   (6U << 4)
#define SPL06_PM_RATE_128                  (7U << 4)

/* ── 气压: 过采样次数 ── */
#define SPL06_PM_PRC_1                     (0U)        /* kP =  524288  */
#define SPL06_PM_PRC_2                     (1U)        /* kP = 1572864  */
#define SPL06_PM_PRC_4                     (2U)        /* kP = 3670016  */
#define SPL06_PM_PRC_8                     (3U)        /* kP = 7864320  */
#define SPL06_PM_PRC_16                    (4U)        /* kP =  253952  */
#define SPL06_PM_PRC_32                    (5U)        /* kP =  516096  */
#define SPL06_PM_PRC_64                    (6U)        /* kP = 1040384  */
#define SPL06_PM_PRC_128                   (7U)        /* kP = 2088960  */

/* ── 温度: 测量速率 ── */
#define SPL06_TMP_RATE_1                   (0U << 4)
#define SPL06_TMP_RATE_2                   (1U << 4)
#define SPL06_TMP_RATE_4                   (2U << 4)
#define SPL06_TMP_RATE_8                   (3U << 4)
#define SPL06_TMP_RATE_16                  (4U << 4)
#define SPL06_TMP_RATE_32                  (5U << 4)
#define SPL06_TMP_RATE_64                  (6U << 4)
#define SPL06_TMP_RATE_128                 (7U << 4)

/* ── 温度: 过采样次数 ── */
#define SPL06_TMP_PRC_1                    (0U)        /* kT =  524288  */
#define SPL06_TMP_PRC_2                    (1U)        /* kT = 1572864  */
#define SPL06_TMP_PRC_4                    (2U)        /* kT = 3670016  */
#define SPL06_TMP_PRC_8                    (3U)        /* kT = 7864320  */
#define SPL06_TMP_PRC_16                   (4U)        /* kT =  253952  */
#define SPL06_TMP_PRC_32                   (5U)        /* kT =  516096  */
#define SPL06_TMP_PRC_64                   (6U)        /* kT = 1040384  */
#define SPL06_TMP_PRC_128                  (7U)        /* kT = 2088960  */

#define SPL06_TMP_CFG_EXT                  (1U << 7)

/* ── 寄存器位定义 ── */
#define SPL06_MEAS_COEF_RDY                0x80
#define SPL06_MEAS_SENSOR_RDY              0x40
#define SPL06_MEAS_TMP_RDY                 0x20
#define SPL06_MEAS_PRS_RDY                 0x10
#define SPL06_MEAS_CTRL_IDLE               0x00
#define SPL06_MEAS_CTRL_PRESS              0x01
#define SPL06_MEAS_CTRL_TEMP               0x02
#define SPL06_MEAS_CTRL_CONT_PRESS         0x05
#define SPL06_MEAS_CTRL_CONT_TEMP          0x06
#define SPL06_MEAS_CTRL_CONT_PRESS_TEMP    0x07

#define SPL06_CFG_P_SHIFT                  (1U << 2)
#define SPL06_CFG_T_SHIFT                  (1U << 3)

#define SPL06_RESET_CMD                    0x89    /* FIFO flush + soft reset */
#define SPL06_CHIP_ID_EXPECTED             0x10

#define SPL06_INT_PRS                      0x01
#define SPL06_INT_TMP                      0x02
#define SPL06_INT_FIFO_FULL                0x04

#define SPL06_FIFO_EMPTY                   0x01
#define SPL06_FIFO_FULL                    0x02

/* ── 当前使用的配置（可根据需求调整）── */
/* 气压+温度同频 4Hz, P测量 106.4ms + T测量 26.6ms = 133ms < 250ms ✓ */
/* 气压: 4Hz / 64次过采样, 噪声 ~5cm */
#define SPL06_PRS_CFG_VAL                  (SPL06_PM_RATE_4   | SPL06_PM_PRC_64)
/* 温度: 4Hz / 32次过采样 */
#define SPL06_TMP_CFG_VAL                  (SPL06_TMP_RATE_4  | SPL06_TMP_PRC_32 | SPL06_TMP_CFG_EXT)

#define SPL06_KP                           1040384.0f  /* PM_PRC_64 */
#define SPL06_KT                           516096.0f   /* TMP_PRC_32 */

/* 软件低通: 0.15@4Hz → τ≈1.7s */
#define SPL06_LPF_ALPHA                    0.15f

/* 基准气压冻结: 开机校准后不再自动跟新. */
#define SPL06_CALIB_WARMUP_SAMPLES         20U       /* 预热: 20样@4Hz = 5s */
#define SPL06_CALIB_AVG_SAMPLES            20U       /* 采平均: 20样@4Hz = 5s */

typedef struct
{
    soft_iic_info_struct iic_obj;
    int16_t c0;
    int16_t c1;
    int32_t c00;
    int32_t c10;
    int16_t c01;
    int16_t c11;
    int16_t c20;
    int16_t c21;
    int16_t c30;
    float initial_pressure;
    float initial_temperature;
    float initial_altitude;
    volatile float pressure;
    volatile float temperature;
    volatile float relative_altitude;
    float filtered_pressure;
    volatile uint8 updated;
    volatile uint8 data_valid;
    uint8 is_initialized;
} spl06_obj_t;

typedef struct
{
    float pressure;
    float temperature;
    float relative_altitude;
    float initial_pressure;
    uint8 valid;
    uint8 updated;
} spl06_data_t;

spl06_obj_t spl06_init(uint32 scl_pin, uint32 sda_pin, uint32 delay);
void spl06_update(device_handle_t *handle);
spl06_data_t spl06_read(device_handle_t *handle, uint8 *updated);
void spl06_zero_altitude(device_handle_t *handle);  /* 当前位置归零 */

/* 用外部绝对高度参考（如激光雷达）持续较准气压基准, 消除漂移.
   ref_height_cm: 外部传感器给出的绝对高度 (cm)
   alpha: 低通系数, 0~1, 越小越平滑, 建议 0.01~0.05 */
void spl06_calibrate_reference(device_handle_t *handle, float ref_height_cm, float alpha);

/* 压力转高度 (cm), 线性化 ISA 公式 */
float spl06_pressure_to_altitude(float pressure, float ref_pressure);

#endif
