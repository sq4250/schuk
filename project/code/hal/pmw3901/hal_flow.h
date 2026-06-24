#pragma once

#include "zf_driver_spi.h"
#include "zf_driver_gpio.h"
#include "zf_common_typedef.h"

typedef struct {
    int16  dx, dy;
    int32  total_x, total_y;
    uint8  squal;
    uint8  fresh;
    uint8  ok;
} flow_data_t;

#ifdef __cplusplus
extern "C" {
#endif

void        hal_flow_init(spi_index_enum spi, spi_clk_pin_enum sck,
                          spi_mosi_pin_enum mosi, spi_miso_pin_enum miso,
                          gpio_pin_enum cs);
void        hal_flow_update(void);
flow_data_t hal_flow_read(void);
void        hal_flow_reset_total(void);

#ifdef __cplusplus
}
#endif
