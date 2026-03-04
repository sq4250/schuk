#ifndef _DEVICE_WIFI_SPI_H_
#define _DEVICE_WIFI_SPI_H_

#include "zf_common_typedef.h"
#include "zf_driver_spi.h"
#include "zf_driver_gpio.h"
#include "zf_common_fifo.h"
#include "device_types.h"

#define WIFI_SPI_RECVIVE_FIFO_SIZE  (1024)
#define WIFI_SPI_READ_TRANSFER      (1)
#define WIFI_SPI_RECVIVE_SIZE       (32)
#define WIFI_SPI_TRANSFER_SIZE      (4088)

typedef enum
{
    // 主机发送的命令
    WIFI_SPI_INVALID1               = 0x00,                     // 无效数据包
    WIFI_SPI_RESET                  = 0x01,                     // 复位命令
    WIFI_SPI_DATA                   = 0x02,                     // 透传数据包
    WIFI_SPI_UDP_SEND               = 0x03,                     // UDP下立即发送命令,默认SPI接收数据后2MS未收到数据自动发送数据
    WIFI_SPI_CLOSE_SOCKET           = 0x04,                     // 断开连接

    WIFI_SPI_SET_WIFI_INFORMATION   = 0x10,                     // 设置WIFI信息命令
    WIFI_SPI_SET_SOCKET_INFORMATION = 0x11,                     // 设置SOCKET信息命令

    WIFI_SPI_GET_VERSION            = 0x20,                     // 获取模块版本
    WIFI_SPI_GET_MAC_ADDR           = 0x21,                     // 获取模块MAC地址
    WIFI_SPI_GET_IP_ADDR            = 0x22,                     // 获取模块IP地址

    // 从机回传的命令
    WIFI_SPI_REPLY_OK               = 0x80,                     // 从机应答的正确命令
    WIFI_SPI_REPLY_ERROR            = 0x81,                     // 从机应答的错误命令

    WIFI_SPI_REPLY_DATA_START       = 0x90,                     // 从机回传的数据包，并且还有数据需要读取
    WIFI_SPI_REPLY_DATA_END         = 0x91,                     // 从机回传的数据包，数据已读取完毕

    WIFI_SPI_REPLY_VERSION          = 0xA0,                     // 从机回复固件版本
    WIFI_SPI_REPLY_MAC_ADDR         = 0xA1,                     // 从机回复本机MAC地址等信息
    WIFI_SPI_REPLY_IP_ADDR          = 0xA2,                     // 从机回复本机IP地址、端口号
    WIFI_SPI_INVALID2               = 0xFF                      // 无效数据包
} wifi_spi_packets_command_enum;

typedef enum
{
    WIFI_SPI_IDLE,
    WIFI_SPI_BUSY,
} wifi_spi_state_enum;

typedef struct
{
    uint8   command;
    uint8   reserve;
    uint16  length;
} wifi_spi_head_struct;

typedef struct
{
    wifi_spi_head_struct  head;
    uint8 buffer[WIFI_SPI_RECVIVE_SIZE];
} wifi_spi_packets_struct;

typedef struct
{
    // 硬件引脚配置
    spi_index_enum    spi_index;
    spi_sck_pin_enum  sck_pin;
    spi_mosi_pin_enum mosi_pin;
    spi_miso_pin_enum miso_pin;
    gpio_pin_enum     cs_pin;
    gpio_pin_enum     int_pin;
    gpio_pin_enum     rst_pin;

    // 通信速率 (例如: 30 * 1000 * 1000)
    uint32            spi_speed;

    // 状态
    volatile wifi_spi_state_enum mutex;
    
    // 缓冲区及FIFO
    fifo_struct       fifo;
    uint8             fifo_buffer[WIFI_SPI_RECVIVE_FIFO_SIZE];
    
    // 模块信息
    char              version[12];
    char              mac_addr[20];
    char              ip_addr_port[25];
    uint8             status; // Initialization status: 0 for success, non-zero for error
} wifi_spi_obj_t;

// API
wifi_spi_obj_t wifi_spi_init(spi_index_enum spi_index, spi_sck_pin_enum sck_pin, 
                     spi_mosi_pin_enum mosi_pin, spi_miso_pin_enum miso_pin,
                     gpio_pin_enum cs_pin, gpio_pin_enum int_pin, gpio_pin_enum rst_pin,
                     uint32 spi_speed,
                     char *wifi_ssid, char *pass_word);

uint8  wifi_spi_wifi_connect(wifi_spi_obj_t *obj, char *wifi_ssid, char *pass_word);
uint8  wifi_spi_socket_connect(wifi_spi_obj_t *obj, char *transport_type, char *ip_addr, char *port, char *local_port);
uint8  wifi_spi_socket_disconnect(wifi_spi_obj_t *obj);
uint8  wifi_spi_udp_send_now(wifi_spi_obj_t *obj);
uint32 wifi_spi_send_buffer(wifi_spi_obj_t *obj, const uint8 *buffer, uint32 length);
uint32 wifi_spi_read_buffer(wifi_spi_obj_t *obj, uint8 *buffer, uint32 length);
uint8  wifi_spi_reset(wifi_spi_obj_t *obj);

#endif
