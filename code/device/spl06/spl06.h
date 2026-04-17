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
#define SPL06_REG_RESET                    0x0C
#define SPL06_REG_COEF_START               0x10

#define SPL06_PRS_CFG_RATE_128HZ           0x70
#define SPL06_TMP_CFG_EXT                  0x80
#define SPL06_CFG_REG_SHIFT_DIS            0x00
#define SPL06_MEAS_CTRL_CONTINUOUS         0x07

#define SPL06_KP                           524288.0f
#define SPL06_KT                           524288.0f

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
    float initial_altitude;
    volatile float pressure;
    volatile float temperature;
    volatile float relative_altitude;
    volatile uint8 updated;
    volatile uint8 data_valid;
    uint8 is_initialized;
} spl06_obj_t;

typedef struct
{
    float pressure;
    float temperature;
    float relative_altitude;
    uint8 valid;
    uint8 updated;
} spl06_data_t;

spl06_obj_t spl06_init(uint32 scl_pin, uint32 sda_pin, uint32 delay);
void spl06_update(device_handle_t *handle);
spl06_data_t spl06_read(device_handle_t *handle, uint8 *updated);

#endif
