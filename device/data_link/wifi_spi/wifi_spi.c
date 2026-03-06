#include "wifi_spi.h"
#include "stdio.h"
#include "string.h"
#include "zf_common_clock.h"
#include "zf_common_debug.h"
#include "zf_common_fifo.h"
#include "zf_driver_delay.h"
#include "zf_driver_gpio.h"
#include "zf_driver_spi.h"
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
    uint8_t   command;
    uint8_t   reserve;
    uint16_t  length;
} wifi_spi_head_struct;

typedef struct {
    wifi_spi_head_struct  head;
    uint8_t buffer[WIFI_SPI_RECVIVE_SIZE];
} wifi_spi_packets_struct;

// --------------------------------------------------------------------------------------------------
// 私有上下文：引脚直接展开存入 obj_data（没有多余的 config 中间层）
// --------------------------------------------------------------------------------------------------
typedef struct {
    // 硬件配置（由 wifi_spi_init 直接写入）
    spi_index_enum    spi_index;
    uint32_t          spi_speed;
    spi_sck_pin_enum  sck_pin;
    spi_mosi_pin_enum mosi_pin;
    spi_miso_pin_enum miso_pin;
    gpio_pin_enum     cs_pin;
    gpio_pin_enum     int_pin;
    gpio_pin_enum     rst_pin;
    // 运行时状态
    volatile wifi_spi_state_enum mutex;
    fifo_struct     fifo;
    uint8_t         buffer[WIFI_SPI_RECVIVE_FIFO_SIZE];
    char            version[12];
    char            mac_addr[20];
} wifi_spi_ctx_t;


static uint8_t wifi_spi_wait_idle(wifi_spi_ctx_t *ctx, uint32_t wait_time)
{
    uint32_t time = 0;
    wait_time = wait_time * 100;
    while(0 == gpio_get_level(ctx->int_pin))
    {
        system_delay_us(10);
        if(++time >= wait_time) return 1;
    }
    return 0;
}

static void wifi_spi_write(wifi_spi_ctx_t *ctx, const uint8_t *buf1, uint16_t len1, const uint8_t *buf2, uint16_t len2)
{
    gpio_low(ctx->cs_pin);
    if(buf1) spi_write_8bit_array(ctx->spi_index, buf1, len1);
    if(buf2) spi_write_8bit_array(ctx->spi_index, buf2, len2);
    gpio_high(ctx->cs_pin);
}

static void wifi_spi_transfer_command(wifi_spi_ctx_t *ctx, wifi_spi_packets_struct *pkts, uint16_t length)
{
    gpio_low(ctx->cs_pin);
    spi_transfer_8bit(ctx->spi_index, (uint8_t *)&pkts->head, (uint8_t *)&pkts->head, sizeof(wifi_spi_head_struct));
    if(length) spi_transfer_8bit(ctx->spi_index, pkts->buffer, pkts->buffer, length);
    gpio_high(ctx->cs_pin);
}

static void wifi_spi_transfer_data(wifi_spi_ctx_t *ctx, const uint8_t *write_data, wifi_spi_packets_struct *read_data, uint16_t length)
{
    gpio_low(ctx->cs_pin);
    read_data->head.command = WIFI_SPI_DATA;
    read_data->head.length  = length;
    spi_transfer_8bit(ctx->spi_index, (uint8_t *)&read_data->head, (uint8_t *)&read_data->head, sizeof(wifi_spi_head_struct));
    if(WIFI_SPI_RECVIVE_SIZE < length) {
        spi_transfer_8bit(ctx->spi_index, write_data, read_data->buffer, WIFI_SPI_RECVIVE_SIZE);
        spi_write_8bit_array(ctx->spi_index, &write_data[WIFI_SPI_RECVIVE_SIZE], length - WIFI_SPI_RECVIVE_SIZE);
    } else {
        memcpy(read_data->buffer, write_data, length);
        spi_transfer_8bit(ctx->spi_index, read_data->buffer, read_data->buffer, WIFI_SPI_RECVIVE_SIZE);
    }
    gpio_high(ctx->cs_pin);
}

static uint8_t wifi_spi_get_parameter(wifi_spi_ctx_t *ctx, wifi_spi_packets_command_enum command, wifi_spi_packets_struct *out, uint32_t timeout)
{
    if(wifi_spi_wait_idle(ctx, timeout)) return 1;
    out->head.command = command;
    wifi_spi_write(ctx, &out->head.command, WIFI_SPI_RECVIVE_SIZE, NULL, 0);
    if(wifi_spi_wait_idle(ctx, timeout)) return 1;
    out->head.command = WIFI_SPI_DATA;
    out->head.length  = 0;
    wifi_spi_transfer_command(ctx, out, WIFI_SPI_RECVIVE_SIZE);
    return 0;
}

static uint8_t link_spi_init(void *obj_data)
{
    wifi_spi_ctx_t *ctx = (wifi_spi_ctx_t *)obj_data;
    fifo_init(&ctx->fifo, FIFO_DATA_8BIT, ctx->buffer, WIFI_SPI_RECVIVE_FIFO_SIZE);

    spi_init(ctx->spi_index, SPI_MODE3, ctx->spi_speed, ctx->sck_pin, ctx->mosi_pin, ctx->miso_pin, SPI_CS_NULL);
    gpio_init(ctx->cs_pin,  GPO, 1, GPO_PUSH_PULL);
    gpio_init(ctx->rst_pin, GPO, 1, GPO_PUSH_PULL);
    gpio_init(ctx->int_pin, GPI, 0, GPI_PULL_DOWN);

    gpio_set_level(ctx->rst_pin, 0);
    system_delay_ms(10);
    gpio_set_level(ctx->rst_pin, 1);
    system_delay_ms(100);
    ctx->mutex = WIFI_SPI_IDLE;

    // 读取固件版本和 MAC 地址
    wifi_spi_packets_struct tmp;
    if(!wifi_spi_get_parameter(ctx, WIFI_SPI_GET_VERSION, &tmp, OTHER_TIME_OUT) && tmp.head.command == WIFI_SPI_REPLY_VERSION)
        memcpy(ctx->version, tmp.buffer, tmp.head.length);
    if(!wifi_spi_get_parameter(ctx, WIFI_SPI_GET_MAC_ADDR, &tmp, OTHER_TIME_OUT) && tmp.head.command == WIFI_SPI_REPLY_MAC_ADDR)
        memcpy(ctx->mac_addr, tmp.buffer, tmp.head.length);

    return 0;
}

static uint32_t link_spi_send(void *obj_data, const uint8_t *buffer, uint32_t length)
{
    wifi_spi_ctx_t *ctx = (wifi_spi_ctx_t *)obj_data;
    wifi_spi_packets_struct tmp;

    if(WIFI_SPI_IDLE != ctx->mutex) return length;
    ctx->mutex = WIFI_SPI_BUSY;

    while(length) {
        uint16_t chunk = (uint16_t)(length > WIFI_SPI_TRANSFER_SIZE ? WIFI_SPI_TRANSFER_SIZE : length);
        if(wifi_spi_wait_idle(ctx, OTHER_TIME_OUT)) break;
        wifi_spi_transfer_data(ctx, buffer, &tmp, chunk);
        if((tmp.head.command == WIFI_SPI_REPLY_DATA_START || tmp.head.command == WIFI_SPI_REPLY_DATA_END) && tmp.head.length)
            fifo_write_buffer(&ctx->fifo, tmp.buffer, tmp.head.length);
        length -= chunk;
        buffer += chunk;
    }

    while(tmp.head.command == WIFI_SPI_REPLY_DATA_START) {
        if(wifi_spi_wait_idle(ctx, OTHER_TIME_OUT)) break;
        tmp.head.command = WIFI_SPI_DATA;
        tmp.head.length  = 0;
        wifi_spi_transfer_command(ctx, &tmp, WIFI_SPI_RECVIVE_SIZE);
        if((tmp.head.command == WIFI_SPI_REPLY_DATA_START || tmp.head.command == WIFI_SPI_REPLY_DATA_END) && tmp.head.length)
            fifo_write_buffer(&ctx->fifo, tmp.buffer, tmp.head.length);
    }

    ctx->mutex = WIFI_SPI_IDLE;
    return length;
}

static uint32_t link_spi_read(void *obj_data, uint8_t *buffer, uint32_t length)
{
    wifi_spi_ctx_t *ctx = (wifi_spi_ctx_t *)obj_data;
    uint32 read_len, written = 0;
    wifi_spi_packets_struct tmp;

    if(fifo_used(&ctx->fifo)) {
        read_len = fifo_used(&ctx->fifo);
        read_len = length < read_len ? length : read_len;
        fifo_read_buffer(&ctx->fifo, buffer, &read_len, FIFO_READ_AND_CLEAN);
        buffer += read_len; length -= read_len; written += read_len;
    }

#if(1 == WIFI_SPI_READ_TRANSFER)
    if(WIFI_SPI_IDLE == ctx->mutex) {
        ctx->mutex = WIFI_SPI_BUSY;
        do {
            if(WIFI_SPI_RECVIVE_SIZE > ctx->fifo.size || wifi_spi_wait_idle(ctx, OTHER_TIME_OUT)) break;
            tmp.head.command = WIFI_SPI_DATA; tmp.head.length = 0;
            wifi_spi_transfer_command(ctx, &tmp, WIFI_SPI_RECVIVE_SIZE);
            if((tmp.head.command == WIFI_SPI_REPLY_DATA_START || tmp.head.command == WIFI_SPI_REPLY_DATA_END) && tmp.head.length) {
                read_len = length >= tmp.head.length ? tmp.head.length : length;
                memcpy(buffer, tmp.buffer, read_len);
                buffer += read_len; length -= read_len; written += read_len;
                if(read_len < tmp.head.length)
                    fifo_write_buffer(&ctx->fifo, tmp.buffer + read_len, tmp.head.length - read_len);
            }
        } while(tmp.head.command == WIFI_SPI_REPLY_DATA_START);
        ctx->mutex = WIFI_SPI_IDLE;
    }
#endif
    return written;
}

static const data_link_ops_t wifi_spi_ops = {
    .init      = link_spi_init,
    .send      = link_spi_send,
    .read      = link_spi_read,
    .set_rx_cb = NULL
};

// ============================================================================
// 工厂方法：与 motor_init / imu_init 统一的接口，返回 data_link_t 值
// ============================================================================
data_link_t wifi_spi_init(
    spi_index_enum    spi_index,
    uint32_t          spi_speed,
    spi_sck_pin_enum  sck_pin,
    spi_mosi_pin_enum mosi_pin,
    spi_miso_pin_enum miso_pin,
    gpio_pin_enum     cs_pin,
    gpio_pin_enum     int_pin,
    gpio_pin_enum     rst_pin)
{
    data_link_t link = {0};
    link.ops = &wifi_spi_ops;

    wifi_spi_ctx_t *ctx = (wifi_spi_ctx_t *)link.obj_data;
    ctx->spi_index = spi_index;
    ctx->spi_speed = spi_speed;
    ctx->sck_pin   = sck_pin;
    ctx->mosi_pin  = mosi_pin;
    ctx->miso_pin  = miso_pin;
    ctx->cs_pin    = cs_pin;
    ctx->int_pin   = int_pin;
    ctx->rst_pin   = rst_pin;

    data_link_init(&link, link.ops);
    return link;
}
