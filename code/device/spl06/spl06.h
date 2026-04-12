#ifndef _DEVICE_SPL06_H_
#define _DEVICE_SPL06_H_

#include "device_types.h"
#include "zf_common_typedef.h"
#include "zf_driver_soft_iic.h"

#define SPL06_I2C_ADDR_DEFAULT        (0x77U)
#define SPL06_I2C_ADDR_SDO_LOW        (0x76U)
#define SPL06_DEFAULT_IIC_DELAY       (100U)

#define SPL06_REG_PRS_B2             (0x00U)
#define SPL06_REG_TMP_B2             (0x03U)
#define SPL06_REG_PRS_CFG            (0x06U)
#define SPL06_REG_TMP_CFG            (0x07U)
#define SPL06_REG_MEAS_CFG           (0x08U)
#define SPL06_REG_CFG_REG            (0x09U)
#define SPL06_REG_RESET              (0x0CU)
#define SPL06_REG_ID                 (0x0DU)
#define SPL06_REG_COEF               (0x10U)

#define SPL06_MEAS_CFG_COEF_RDY      (0x80U)
#define SPL06_MEAS_CFG_SENSOR_RDY    (0x40U)
#define SPL06_MEAS_CFG_TMP_RDY       (0x20U)
#define SPL06_MEAS_CFG_PRS_RDY       (0x10U)

#define SPL06_MEAS_CTRL_IDLE         (0x00U)
#define SPL06_MEAS_CTRL_CONTINUOUS   (0x07U)

#define SPL06_TMP_CFG_EXT_SENSOR     (0x80U)

#define SPL06_CFG_T_SHIFT            (0x08U)
#define SPL06_CFG_P_SHIFT            (0x04U)

#define SPL06_RESET_SOFT_RST         (0x09U)
#define SPL06_ID_PRODUCT_MASK        (0xF0U)
#define SPL06_ID_PRODUCT_VALUE       (0x10U)

#define SPL06_READY_TIMEOUT_MS       (60U)
#define SPL06_INIT_RETRY_DELAY_MS    (1U)

typedef enum
{
    SPL06_STATUS_VALID = 0,
    SPL06_STATUS_NOT_READY,
    SPL06_STATUS_HW_ERROR,
} spl06_status_enum;

typedef enum
{
    SPL06_RATE_1HZ = 0,
    SPL06_RATE_2HZ,
    SPL06_RATE_4HZ,
    SPL06_RATE_8HZ,
    SPL06_RATE_16HZ,
    SPL06_RATE_32HZ,
    SPL06_RATE_64HZ,
    SPL06_RATE_128HZ,
} spl06_rate_enum;

typedef enum
{
    SPL06_OVERSAMPLING_SINGLE = 0,
    SPL06_OVERSAMPLING_2X,
    SPL06_OVERSAMPLING_4X,
    SPL06_OVERSAMPLING_8X,
    SPL06_OVERSAMPLING_16X,
    SPL06_OVERSAMPLING_32X,
    SPL06_OVERSAMPLING_64X,
    SPL06_OVERSAMPLING_128X,
} spl06_oversampling_enum;

typedef struct
{
    uint8 pressure_rate;
    uint8 pressure_oversampling;
    uint8 temperature_rate;
    uint8 temperature_oversampling;
} spl06_config_t;

typedef struct
{
    float pressure_pa;
    float pressure_hpa;
    float temperature_c;
    int32 raw_pressure;
    int32 raw_temperature;
    uint8 status;
    uint8 updated;
    uint32 update_seq;
} spl06_data_t;

typedef struct
{
    soft_iic_info_struct soft_iic_obj;
    spl06_config_t config;

    int16 c0;
    int16 c1;
    int32 c00;
    int32 c10;
    int16 c01;
    int16 c11;
    int16 c20;
    int16 c21;
    int16 c30;

    volatile float pressure_pa;
    volatile float temperature_c;
    volatile int32 raw_pressure;
    volatile int32 raw_temperature;
    volatile uint8 status;
    volatile uint8 updated;
    volatile uint8 temperature_valid;
    volatile uint32 update_seq;
} spl06_obj_t;

#ifdef __cplusplus
extern "C"
{
#endif

spl06_config_t spl06_get_default_config(void);
spl06_obj_t spl06_init(uint32 scl_pin, uint32 sda_pin, uint8 i2c_addr, const spl06_config_t *config);
uint8 spl06_configure(device_handle_t *handle, const spl06_config_t *config);
uint8 spl06_update(device_handle_t *handle);
spl06_data_t spl06_read(device_handle_t *handle, uint8 *updated);

#ifdef __cplusplus
}
#endif

#endif
