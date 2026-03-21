#ifndef _DEVICE_PMW3901_H_
#define _DEVICE_PMW3901_H_

#include "zf_common_typedef.h"
#include "zf_driver_spi.h"
#include "zf_driver_gpio.h"
#include "device_types.h"

#define PMW3901_SPI_MODE                (SPI_MODE3)
#define PMW3901_SPI_SPEED               (2 * 1000 * 1000)
#define PMW3901_TIMEOUT_COUNT           (0x00FF)

#define PMW3901_REG_PRODUCT_ID          (0x00)
#define PMW3901_REG_REVISION_ID         (0x01)
#define PMW3901_REG_MOTION              (0x02)
#define PMW3901_REG_DELTA_X_L           (0x03)
#define PMW3901_REG_DELTA_X_H           (0x04)
#define PMW3901_REG_DELTA_Y_L           (0x05)
#define PMW3901_REG_DELTA_Y_H           (0x06)
#define PMW3901_REG_SQUAL               (0x07)
#define PMW3901_REG_RAW_DATA_SUM        (0x08)
#define PMW3901_REG_MAX_RAW_DATA        (0x09)
#define PMW3901_REG_MIN_RAW_DATA        (0x0A)
#define PMW3901_REG_SHUTTER_LOWER       (0x0B)
#define PMW3901_REG_SHUTTER_UPPER       (0x0C)
#define PMW3901_REG_OBSERVATION         (0x15)
#define PMW3901_REG_MOTION_BURST        (0x16)
#define PMW3901_REG_POWER_UP_RESET      (0x3A)
#define PMW3901_REG_SHUTDOWN            (0x3B)
#define PMW3901_REG_RESOLUTION          (0x4E)
#define PMW3901_REG_RAWDATA_GRAB        (0x58)
#define PMW3901_REG_RAWDATA_GRAB_STATUS (0x59)
#define PMW3901_REG_INVERSE_PRODUCT_ID  (0x5F)


#define PMW3901_PRODUCT_ID              (0x49)

typedef struct
{
    spi_index_enum spi;
    spi_sck_pin_enum sck;
    spi_mosi_pin_enum mosi;
    spi_miso_pin_enum miso;
    gpio_pin_enum cs;
} pmw3901_obj_t;

typedef struct
{
    uint8 status;
    int16 delta_x;
    int16 delta_y;
    int32 total_x;
    int32 total_y;
    uint8 squal;
    uint8 updated;
} pmw3901_data_t;

#ifdef __cplusplus
extern "C"
{
#endif

pmw3901_obj_t pmw3901_init(spi_index_enum spi,
                           spi_sck_pin_enum sck,
                           spi_mosi_pin_enum mosi,
                           spi_miso_pin_enum miso,
                           gpio_pin_enum cs);

void pmw3901_update(device_handle_t *handle);
pmw3901_data_t pmw3901_read(device_handle_t *handle, uint8 *updated);
void pmw3901_reset_total(device_handle_t *handle);

#ifdef __cplusplus
}
#endif

#endif
