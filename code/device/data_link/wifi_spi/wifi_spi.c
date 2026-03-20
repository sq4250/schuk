#include "wifi_spi.h"
#include "stdio.h"
#include "string.h"
#include "zf_common_clock.h"
#include "system/log/system_log.h"
#include "zf_common_fifo.h"
#include "zf_driver_delay.h"
#include "zf_driver_gpio.h"
#include "zf_driver_spi.h"
#include "zf_device_type.h"

static uint8 wifi_spi_wait_idle(wifi_spi_ctx_t *ctx, uint32 wait_time)
{
    uint32 time = 0;
    wait_time = wait_time * 100;
    while(0 == gpio_get_level(ctx->int_pin))
    {
        system_delay_us(10);
        if(++time >= wait_time) return 1;
    }
    return 0;
}

static void wifi_spi_write(wifi_spi_ctx_t *ctx, const uint8 *buf1, uint16 len1, const uint8 *buf2, uint16 len2)
{
    gpio_low(ctx->cs_pin);
    if(buf1) spi_write_8bit_array(ctx->spi_index, buf1, len1);
    if(buf2) spi_write_8bit_array(ctx->spi_index, buf2, len2);
    gpio_high(ctx->cs_pin);
}

static void wifi_spi_transfer_command(wifi_spi_ctx_t *ctx, wifi_spi_packets_struct *pkts, uint16 length)
{
    gpio_low(ctx->cs_pin);
    spi_transfer_8bit(ctx->spi_index, (uint8 *)&pkts->head, (uint8 *)&pkts->head, sizeof(wifi_spi_head_struct));
    if(length) spi_transfer_8bit(ctx->spi_index, pkts->buffer, pkts->buffer, length);
    gpio_high(ctx->cs_pin);
}

static void wifi_spi_transfer_data(wifi_spi_ctx_t *ctx, const uint8 *write_data, wifi_spi_packets_struct *read_data, uint16 length)
{
    gpio_low(ctx->cs_pin);
    read_data->head.command = WIFI_SPI_DATA;
    read_data->head.length  = length;
    spi_transfer_8bit(ctx->spi_index, (uint8 *)&read_data->head, (uint8 *)&read_data->head, sizeof(wifi_spi_head_struct));
    if(WIFI_SPI_RECVIVE_SIZE < length) {
        spi_transfer_8bit(ctx->spi_index, write_data, read_data->buffer, WIFI_SPI_RECVIVE_SIZE);
        spi_write_8bit_array(ctx->spi_index, &write_data[WIFI_SPI_RECVIVE_SIZE], length - WIFI_SPI_RECVIVE_SIZE);
    } else {
        memcpy(read_data->buffer, write_data, length);
        spi_transfer_8bit(ctx->spi_index, read_data->buffer, read_data->buffer, WIFI_SPI_RECVIVE_SIZE);
    }
    gpio_high(ctx->cs_pin);
}

static uint8 wifi_spi_get_parameter(wifi_spi_ctx_t *ctx, wifi_spi_packets_command_enum command, wifi_spi_packets_struct *out, uint32 timeout)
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

static uint8 link_spi_init(void *obj_data, const void *cfg)
{
    wifi_spi_ctx_t *ctx = (wifi_spi_ctx_t *)obj_data;
    const wifi_spi_config_t *init_cfg = (const wifi_spi_config_t *)cfg;

    if (NULL == init_cfg)
    {
        return 1;
    }

    ctx->spi_index = init_cfg->spi_index;
    ctx->spi_speed = init_cfg->spi_speed;
    ctx->sck_pin   = init_cfg->sck_pin;
    ctx->mosi_pin  = init_cfg->mosi_pin;
    ctx->miso_pin  = init_cfg->miso_pin;
    ctx->cs_pin    = init_cfg->cs_pin;
    ctx->int_pin   = init_cfg->int_pin;
    ctx->rst_pin   = init_cfg->rst_pin;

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

static uint32 link_spi_send(void *obj_data, const uint8 *buffer, uint32 length)
{
    wifi_spi_ctx_t *ctx = (wifi_spi_ctx_t *)obj_data;
    wifi_spi_packets_struct tmp;

    if(WIFI_SPI_IDLE != ctx->mutex) return length;
    ctx->mutex = WIFI_SPI_BUSY;

    while(length) {
        uint16 chunk = (uint16)(length > WIFI_SPI_TRANSFER_SIZE ? WIFI_SPI_TRANSFER_SIZE : length);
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

static uint32 link_spi_read(void *obj_data, uint8 *buffer, uint32 length)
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
    .rx_isr    = NULL,
    .get_uart_index = NULL
};

const data_link_ops_t *wifi_spi_get_ops(void)
{
    return &wifi_spi_ops;
}
