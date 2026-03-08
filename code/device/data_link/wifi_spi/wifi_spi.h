#ifndef _DEVICE_WIFI_SPI_H_
#define _DEVICE_WIFI_SPI_H_

#include "zf_common_typedef.h"
#include "data_link.h"
#include "zf_common_fifo.h"
#include "zf_driver_spi.h"
#include "zf_driver_gpio.h"
#include "zf_device_type.h"

// --------------------------------------------------------------------------------------------------
// 内部常量
// --------------------------------------------------------------------------------------------------
#define WIFI_SPI_RECVIVE_FIFO_SIZE  (1024)
#define WIFI_SPI_READ_TRANSFER      (1)
#define OTHER_TIME_OUT              1000
#define WIFI_SPI_RECVIVE_SIZE       (32)
#define WIFI_SPI_TRANSFER_SIZE      (4088)

typedef enum {
    WIFI_SPI_INVALID1               = 0x00,
    WIFI_SPI_RESET                  = 0x01,
    WIFI_SPI_DATA                   = 0x02,
    WIFI_SPI_UDP_SEND               = 0x03,
    WIFI_SPI_CLOSE_SOCKET           = 0x04,
    WIFI_SPI_SET_WIFI_INFORMATION   = 0x10,
    WIFI_SPI_SET_SOCKET_INFORMATION = 0x11,
    WIFI_SPI_SET_WIFI_SCAN          = 0x12,
    WIFI_SPI_SET_READ_LENGTH        = 0x13,
    WIFI_SPI_GET_VERSION            = 0x20,
    WIFI_SPI_GET_MAC_ADDR           = 0x21,
    WIFI_SPI_GET_IP_ADDR            = 0x22,
    WIFI_SPI_GET_TIME1              = 0x23,
    WIFI_SPI_GET_TIME2              = 0x24,
    WIFI_SPI_GET_TIME3              = 0x25,
    WIFI_SPI_REPLY_OK               = 0x80,
    WIFI_SPI_REPLY_ERROR            = 0x81,
    WIFI_SPI_REPLY_DATA_START       = 0x90,
    WIFI_SPI_REPLY_DATA_END         = 0x91,
    WIFI_SPI_REPLY_VERSION          = 0xA0,
    WIFI_SPI_REPLY_MAC_ADDR         = 0xA1,
    WIFI_SPI_REPLY_IP_ADDR          = 0xA2,
    WIFI_SPI_REPLY_TIME1            = 0xA3,
    WIFI_SPI_REPLY_TIME2            = 0xA4,
    WIFI_SPI_REPLY_TIME3            = 0xA5,
    WIFI_SPI_INVALID2               = 0xFF
} wifi_spi_packets_command_enum;

typedef enum {
    WIFI_SPI_IDLE,
    WIFI_SPI_BUSY,
} wifi_spi_state_enum;

typedef struct {
    uint8   command;
    uint8   reserve;
    uint16  length;
} wifi_spi_head_struct;

typedef struct {
    wifi_spi_head_struct  head;
    uint8 buffer[WIFI_SPI_RECVIVE_SIZE];
} wifi_spi_packets_struct;

typedef struct {
    spi_index_enum    spi_index;
    uint32            spi_speed;
    spi_sck_pin_enum  sck_pin;
    spi_mosi_pin_enum mosi_pin;
    spi_miso_pin_enum miso_pin;
    gpio_pin_enum     cs_pin;
    gpio_pin_enum     int_pin;
    gpio_pin_enum     rst_pin;
} wifi_spi_config_t;

typedef struct {
    spi_index_enum    spi_index;
    uint32            spi_speed;
    spi_sck_pin_enum  sck_pin;
    spi_mosi_pin_enum mosi_pin;
    spi_miso_pin_enum miso_pin;
    gpio_pin_enum     cs_pin;
    gpio_pin_enum     int_pin;
    gpio_pin_enum     rst_pin;
    volatile wifi_spi_state_enum mutex;
    fifo_struct       fifo;
    uint8             buffer[WIFI_SPI_RECVIVE_FIFO_SIZE];
    char              version[12];
    char              mac_addr[20];
} wifi_spi_ctx_t;

#ifdef __cplusplus
extern "C"
{
#endif

    const data_link_ops_t *wifi_spi_get_ops(void);

#ifdef __cplusplus
}
#endif

#endif // _DEVICE_WIFI_SPI_H_
