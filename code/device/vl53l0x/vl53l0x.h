#ifndef _DEVICE_VL53L0X_H_
#define _DEVICE_VL53L0X_H_

#include "zf_common_typedef.h"
#include "zf_driver_gpio.h"
#include "zf_driver_soft_iic.h"

#define VL53L0X_DEFAULT_ADDRESS       (0x29)
#define VL53L0X_DEFAULT_IIC_DELAY     (100)

#define VL53L0X_MODE_DEFAULT          (0)
#define VL53L0X_MODE_HIGH_ACCURACY    (1)
#define VL53L0X_MODE_LONG_RANGE       (2)
#define VL53L0X_MODE_HIGH_SPEED       (3)

#define VL53L0X_STATUS_VALID          (0x00)

typedef struct
{
    uint16 distance_mm;
    uint16 signal_rate;
    uint16 ambient_rate;
    uint8 range_status;
} vl53l0x_data_t;

typedef struct
{
    soft_iic_info_struct iic;
    gpio_pin_enum xshut_pin;
    uint8 address;
    uint8 status;
    uint8 mode;
    uint8 continuous_mode;
    uint8 stop_variable;
    uint16 last_distance_mm;
    uint8 last_range_status;
} vl53l0x_obj_t;

#ifdef __cplusplus
extern "C"
{
#endif

vl53l0x_obj_t vl53l0x_init(gpio_pin_enum scl_pin,
                           gpio_pin_enum sda_pin,
                           gpio_pin_enum xshut_pin,
                           uint8 address,
                           uint32 soft_iic_delay);

uint8 vl53l0x_start_continuous(vl53l0x_obj_t *obj);
uint8 vl53l0x_stop_continuous(vl53l0x_obj_t *obj);
uint8 vl53l0x_data_ready(vl53l0x_obj_t *obj);
uint8 vl53l0x_read(vl53l0x_obj_t *obj, uint16 *distance_mm, uint8 *range_status);
uint8 vl53l0x_read_full(vl53l0x_obj_t *obj, vl53l0x_data_t *data);
uint8 vl53l0x_set_mode(vl53l0x_obj_t *obj, uint8 mode);

#ifdef __cplusplus
}
#endif

#endif