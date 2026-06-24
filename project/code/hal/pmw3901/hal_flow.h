#ifndef _HAL_FLOW_H_
#define _HAL_FLOW_H_

#include "zf_driver_spi.h"
#include "zf_driver_gpio.h"
#include "zf_common_typedef.h"

/* ── 光流传感器数据 ── */
typedef struct {
    int16  dx, dy;          /* 本次增量 */
    int32  total_x, total_y; /* 累计位移 */
    uint8  squal;            /* 表面质量 */
    uint8  fresh;            /* 是否有新数据 */
    uint8  ok;               /* 传感器状态: 0=未初始化, 1=正常, 2=自检失败 */
} flow_data_t;

#ifdef __cplusplus
extern "C" {
#endif

void       hal_flow_init(spi_index_enum    spi,
                         spi_sck_pin_enum  sck,
                         spi_mosi_pin_enum mosi,
                         spi_miso_pin_enum miso,
                         gpio_pin_enum     cs);
void       hal_flow_update(void);
flow_data_t hal_flow_read(void);
void       hal_flow_reset_total(void);

#ifdef __cplusplus
}
#endif

#endif
