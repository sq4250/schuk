#ifndef _DEVICE_WIFI_SPI_H_
#define _DEVICE_WIFI_SPI_H_

#include "data_link.h"
#include "zf_driver_spi.h"
#include "zf_driver_gpio.h"

#ifdef __cplusplus
extern "C"
{
#endif

    typedef struct {
        spi_index_enum    spi_index;
        uint32_t          spi_speed;
        spi_sck_pin_enum  sck_pin;
        spi_mosi_pin_enum mosi_pin;
        spi_miso_pin_enum miso_pin;
        gpio_pin_enum     cs_pin;
        gpio_pin_enum     int_pin;
        gpio_pin_enum     rst_pin;
    } wifi_spi_config_t;

    // 初始化 WIFI SPI 设备，返回完整的 data_link_t 对象（与 imu_init / motor_init 一致）
    data_link_t wifi_spi_init(
        spi_index_enum    spi_index,
        uint32_t          spi_speed,
        spi_sck_pin_enum  sck_pin,
        spi_mosi_pin_enum mosi_pin,
        spi_miso_pin_enum miso_pin,
        gpio_pin_enum     cs_pin,
        gpio_pin_enum     int_pin,
        gpio_pin_enum     rst_pin
    );

#ifdef __cplusplus
}
#endif

#endif // _DEVICE_WIFI_SPI_H_
