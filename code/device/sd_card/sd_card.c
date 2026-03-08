#include "sd_card.h"

#include <string.h>

static vuint8 sd_spi_rw(const sd_obj_t *sd, vuint8 data)
{
    uint8 tx = (uint8)data;
    uint8 rx = 0xFF;
    spi_transfer_8bit(sd->spi, &tx, &rx, 1);
    return (vuint8)rx;
}

static vuint8 sd_wait_ready(sd_obj_t *sd)
{
    vuint32 t = 0;
    do
    {
        if (sd_spi_rw(sd, 0xFF) == 0xFF)
        {
            return 0;
        }
        t++;
    } while (t < SD_READY_TIMEOUT);
    return 1;
}

static void sd_deselect(sd_obj_t *sd)
{
    gpio_high(sd->cs);
    sd_spi_rw(sd, 0xFF);
}

static vuint8 sd_select(sd_obj_t *sd)
{
    gpio_low(sd->cs);
    if (sd_wait_ready(sd) == 0)
    {
        return 0;
    }
    sd_deselect(sd);
    return 1;
}

static void sd_spi_speed_low(sd_obj_t *sd)
{
    spi_init(sd->spi, SD_SPI_MODE, SD_SPI_BAUD_LOW, sd->sck, sd->mosi, sd->miso, SPI_CS_NULL);
}

static void sd_spi_speed_high(sd_obj_t *sd)
{
    spi_init(sd->spi, SD_SPI_MODE, SD_SPI_BAUD_HIGH, sd->sck, sd->mosi, sd->miso, SPI_CS_NULL);
}

static void sd_spi_prepare(sd_obj_t *sd)
{
    sd_spi_speed_low(sd);
    gpio_init(sd->cs, GPO, 1, GPO_PUSH_PULL);
    gpio_high(sd->cs);
}

static vuint8 sd_send_cmd(sd_obj_t *sd, vuint8 cmd, vuint32 arg, vuint8 crc)
{
    vuint8 resp;
    vuint8 retry;

    sd_deselect(sd);
    if (sd_select(sd))
    {
        return 0xFF;
    }

    sd_spi_rw(sd, (vuint8)(cmd | 0x40));
    sd_spi_rw(sd, (vuint8)(arg >> 24));
    sd_spi_rw(sd, (vuint8)(arg >> 16));
    sd_spi_rw(sd, (vuint8)(arg >> 8));
    sd_spi_rw(sd, (vuint8)arg);
    sd_spi_rw(sd, crc);

    if (cmd == SD_CMD12)
    {
        sd_spi_rw(sd, 0xFF);
    }

    retry = SD_CMD_RETRY;
    do
    {
        resp = sd_spi_rw(sd, 0xFF);
    } while ((resp & 0x80U) && retry--);

    return resp;
}

static vuint8 sd_get_response(sd_obj_t *sd, vuint8 response)
{
    vuint16 count = 0xFFFF;
    while ((sd_spi_rw(sd, 0xFF) != response) && count)
    {
        count--;
    }
    return count ? MSD_RESPONSE_NO_ERROR : MSD_RESPONSE_FAILURE;
}

static vuint8 sd_recv_data(sd_obj_t *sd, uint8 *buf, vuint16 len)
{
    if (sd_get_response(sd, SD_TOKEN_SINGLE))
    {
        return 1;
    }

    while (len--)
    {
        *buf = sd_spi_rw(sd, 0xFF);
        buf++;
    }

    sd_spi_rw(sd, 0xFF);
    sd_spi_rw(sd, 0xFF);
    return 0;
}

static vuint8 sd_send_block(sd_obj_t *sd, const uint8 *buf, vuint8 token)
{
    vuint16 resp;
    if (sd_wait_ready(sd))
    {
        return 1;
    }

    sd_spi_rw(sd, token);

    if (token != SD_TOKEN_STOP)
    {
        for (vuint16 i = 0; i < SD_SECTOR_SIZE; i++)
        {
            sd_spi_rw(sd, buf[i]);
        }
        sd_spi_rw(sd, 0xFF);
        sd_spi_rw(sd, 0xFF);

        resp = sd_spi_rw(sd, 0xFF);
        if ((resp & 0x1FU) != 0x05U)
        {
            return 2;
        }
    }
    return 0;
}

static vuint8 sd_get_csd(sd_obj_t *sd, uint8 *csd_data)
{
    vuint8 resp = sd_send_cmd(sd, SD_CMD9, 0, 0x01);
    if (resp == 0)
    {
        resp = sd_recv_data(sd, csd_data, 16);
    }
    sd_deselect(sd);
    return resp ? 1 : 0;
}

static vuint8 sd_card_initialize(sd_obj_t *sd)
{
    vuint8 resp;
    vuint16 retry;
    vuint8 ocr[4];

    sd_spi_prepare(sd);

    for (vuint16 i = 0; i < 10; i++)
    {
        sd_spi_rw(sd, 0xFF);
    }

    retry = 20;
    do
    {
        resp = sd_send_cmd(sd, SD_CMD0, 0, 0x95);
    } while ((resp != 0x01U) && retry--);

    sd->type = SD_TYPE_ERR;

    if (resp == 0x01U)
    {
        if (sd_send_cmd(sd, SD_CMD8, 0x1AA, 0x87) == 1)
        {
            for (vuint8 i = 0; i < 4; i++)
            {
                ocr[i] = sd_spi_rw(sd, 0xFF);
            }
            if (ocr[2] == 0x01U && ocr[3] == 0xAAU)
            {
                retry = 0xFFFEU;
                do
                {
                    sd_send_cmd(sd, SD_CMD55, 0, 0x01);
                    resp = sd_send_cmd(sd, SD_CMD41, 0x40000000, 0x01);
                } while (resp && retry--);

                if (retry && sd_send_cmd(sd, SD_CMD58, 0, 0x01) == 0)
                {
                    for (vuint8 i = 0; i < 4; i++)
                    {
                        ocr[i] = sd_spi_rw(sd, 0xFF);
                    }
                    sd->type = (ocr[0] & 0x40U) ? SD_TYPE_V2HC : SD_TYPE_V2;
                }
            }
        }
        else
        {
            resp = sd_send_cmd(sd, SD_CMD55, 0, 0x01);
            resp = sd_send_cmd(sd, SD_CMD41, 0, 0x01);
            if (resp <= 1)
            {
                sd->type = SD_TYPE_V1;
                retry = 0xFFFEU;
                do
                {
                    sd_send_cmd(sd, SD_CMD55, 0, 0x01);
                    resp = sd_send_cmd(sd, SD_CMD41, 0, 0x01);
                } while (resp && retry--);
            }
            else
            {
                sd->type = SD_TYPE_MMC;
                retry = 0xFFFEU;
                do
                {
                    resp = sd_send_cmd(sd, SD_CMD1, 0, 0x01);
                } while (resp && retry--);
            }
            if (retry == 0 || sd_send_cmd(sd, SD_CMD16, SD_SECTOR_SIZE, 0x01))
            {
                sd->type = SD_TYPE_ERR;
            }
        }
    }

    sd_deselect(sd);
    sd_spi_speed_high(sd);

    if (sd->type)
    {
        return 0;
    }
    if (resp)
    {
        return resp;
    }
    return 0xAA;
}

sd_obj_t sd_card_init(spi_index_enum spi, spi_sck_pin_enum sck, spi_mosi_pin_enum mosi, spi_miso_pin_enum miso, gpio_pin_enum cs)
{
    sd_obj_t sd;
    memset(&sd, 0, sizeof(sd));

    sd.spi = spi;
    sd.sck = sck;
    sd.mosi = mosi;
    sd.miso = miso;
    sd.cs = cs;
    sd.type = SD_TYPE_ERR;
    sd.status = 0;

    if (sd_card_initialize(&sd) == 0)
    {
        sd.status = 1;
    }

    return sd;
}

vuint8 sd_card_read(sd_obj_t *sd, uint8 *buf, vuint32 sector, vuint8 count)
{
    vuint8 resp = 1;

    if (!sd || !sd->status)
    {
        return resp;
    }

    if (sd->type != SD_TYPE_V2HC)
    {
        sector <<= 9;
    }

    if (count == 1)
    {
        resp = sd_send_cmd(sd, SD_CMD17, sector, 0x01);
        if (resp == 0)
        {
            resp = sd_recv_data(sd, buf, SD_SECTOR_SIZE);
        }
    }
    else
    {
        resp = sd_send_cmd(sd, SD_CMD18, sector, 0x01);
        while (count-- && resp == 0)
        {
            resp = sd_recv_data(sd, buf, SD_SECTOR_SIZE);
            buf += SD_SECTOR_SIZE;
        }
        sd_send_cmd(sd, SD_CMD12, 0, 0x01);
    }

    sd_deselect(sd);
    return resp;
}

vuint8 sd_card_write(sd_obj_t *sd, const uint8 *buf, vuint32 sector, vuint8 count)
{
    vuint8 resp = 1;

    if (!sd || !sd->status)
    {
        return resp;
    }

    if (sd->type != SD_TYPE_V2HC)
    {
        sector *= SD_SECTOR_SIZE;
    }

    if (count == 1)
    {
        resp = sd_send_cmd(sd, SD_CMD24, sector, 0x01);
        if (resp == 0)
        {
            resp = sd_send_block(sd, buf, SD_TOKEN_SINGLE);
        }
    }
    else
    {
        if (sd->type != SD_TYPE_MMC)
        {
            sd_send_cmd(sd, SD_CMD55, 0, 0x01);
            sd_send_cmd(sd, SD_CMD23, count, 0x01);
        }
        resp = sd_send_cmd(sd, SD_CMD25, sector, 0x01);
        if (resp == 0)
        {
            do
            {
                resp = sd_send_block(sd, buf, SD_TOKEN_MULTI);
                buf += SD_SECTOR_SIZE;
            } while (--count && resp == 0);
            resp = sd_send_block(sd, NULL, SD_TOKEN_STOP);
        }
    }

    sd_deselect(sd);
    return resp;
}

vuint32 sd_card_get_sector_count(sd_obj_t *sd)
{
    uint8 csd[16];
    vuint32 capacity = 0;

    if (!sd || !sd->status)
    {
        return 0;
    }

    if (sd_get_csd(sd, csd))
    {
        return 0;
    }

    if ((csd[0] & 0xC0U) == 0x40U)
    {
        vuint16 csize = (vuint16)csd[9] + ((vuint16)csd[8] << 8) + 1U;
        capacity = ((vuint32)csize) << 10;
    }
    else
    {
        vuint8 n = (vuint8)((csd[5] & 15U) + ((csd[10] & 128U) >> 7) + ((csd[9] & 3U) << 1) + 2U);
        vuint16 csize = (vuint16)((csd[8] >> 6) + ((vuint16)csd[7] << 2) + ((vuint16)(csd[6] & 3U) << 10) + 1U);
        capacity = ((vuint32)csize) << (n - 9U);
    }

    return capacity;
}

vuint8 sd_card_get_type(const sd_obj_t *sd)
{
    if (!sd)
    {
        return SD_TYPE_ERR;
    }
    return sd->type;
}

// 写入不同类型数据的接口实现
vuint8 sd_card_write_string(sd_obj_t *sd, const char *str, vuint32 sector)
{
    if (!sd || !sd->status || !str)
    {
        return 1;
    }

    vuint16 len = (vuint16)strlen(str);
    if (len >= SD_SECTOR_SIZE)
    {
        len = SD_SECTOR_SIZE - 1;
    }

    uint8 buf[SD_SECTOR_SIZE];
    memset((void *)buf, 0, SD_SECTOR_SIZE);
    memcpy((void *)buf, (const void *)str, len);

    return sd_card_write(sd, buf, sector, 1);
}

vuint8 sd_card_write_uint8(sd_obj_t *sd, vuint8 data, vuint32 sector, vuint16 offset)
{
    if (!sd || !sd->status || offset >= SD_SECTOR_SIZE)
    {
        return 1;
    }

    uint8 buf[SD_SECTOR_SIZE];
    if (sd_card_read(sd, buf, sector, 1) != 0)
    {
        return 1;
    }

    buf[offset] = data;
    return sd_card_write(sd, buf, sector, 1);
}

vuint8 sd_card_write_uint16(sd_obj_t *sd, vuint16 data, vuint32 sector, vuint16 offset)
{
    if (!sd || !sd->status || offset + 1 >= SD_SECTOR_SIZE)
    {
        return 1;
    }

    uint8 buf[SD_SECTOR_SIZE];
    if (sd_card_read(sd, buf, sector, 1) != 0)
    {
        return 1;
    }

    buf[offset] = (vuint8)(data & 0xFF);
    buf[offset + 1] = (vuint8)((data >> 8) & 0xFF);
    return sd_card_write(sd, buf, sector, 1);
}

vuint8 sd_card_write_uint32(sd_obj_t *sd, vuint32 data, vuint32 sector, vuint16 offset)
{
    if (!sd || !sd->status || offset + 3 >= SD_SECTOR_SIZE)
    {
        return 1;
    }

    uint8 buf[SD_SECTOR_SIZE];
    if (sd_card_read(sd, buf, sector, 1) != 0)
    {
        return 1;
    }

    buf[offset] = (vuint8)(data & 0xFF);
    buf[offset + 1] = (vuint8)((data >> 8) & 0xFF);
    buf[offset + 2] = (vuint8)((data >> 16) & 0xFF);
    buf[offset + 3] = (vuint8)((data >> 24) & 0xFF);
    return sd_card_write(sd, buf, sector, 1);
}

vuint8 sd_card_write_int8(sd_obj_t *sd, vint8 data, vuint32 sector, vuint16 offset)
{
    return sd_card_write_uint8(sd, (vuint8)data, sector, offset);
}

vuint8 sd_card_write_int16(sd_obj_t *sd, vint16 data, vuint32 sector, vuint16 offset)
{
    return sd_card_write_uint16(sd, (vuint16)data, sector, offset);
}

vuint8 sd_card_write_int32(sd_obj_t *sd, vint32 data, vuint32 sector, vuint16 offset)
{
    return sd_card_write_uint32(sd, (vuint32)data, sector, offset);
}

vuint8 sd_card_write_float(sd_obj_t *sd, float data, vuint32 sector, vuint16 offset)
{
    if (!sd || !sd->status || offset + 3 >= SD_SECTOR_SIZE)
    {
        return 1;
    }

    uint8 *p = (uint8 *)&data;
    uint8 buf[SD_SECTOR_SIZE];
    if (sd_card_read(sd, buf, sector, 1) != 0)
    {
        return 1;
    }

    buf[offset] = p[0];
    buf[offset + 1] = p[1];
    buf[offset + 2] = p[2];
    buf[offset + 3] = p[3];
    return sd_card_write(sd, buf, sector, 1);
}

vuint8 sd_card_write_buffer(sd_obj_t *sd, const uint8 *buf, vuint16 len, vuint32 sector, vuint16 offset)
{
    if (!sd || !sd->status || !buf || len == 0 || offset >= SD_SECTOR_SIZE)
    {
        return 1;
    }

    if (offset + len > SD_SECTOR_SIZE)
    {
        len = SD_SECTOR_SIZE - offset;
    }

    uint8 sector_buf[SD_SECTOR_SIZE];
    if (sd_card_read(sd, sector_buf, sector, 1) != 0)
    {
        return 1;
    }

    memcpy((void *)&sector_buf[offset], (const void *)buf, len);
    return sd_card_write(sd, sector_buf, sector, 1);
}

vuint8 sd_card_write_struct(sd_obj_t *sd, const void *data, vuint16 size, vuint32 sector, vuint16 offset)
{
    if (!sd || !sd->status || !data || size == 0 || offset >= SD_SECTOR_SIZE)
    {
        return 1;
    }

    if (offset + size > SD_SECTOR_SIZE)
    {
        size = SD_SECTOR_SIZE - offset;
    }

    uint8 sector_buf[SD_SECTOR_SIZE];
    if (sd_card_read(sd, sector_buf, sector, 1) != 0)
    {
        return 1;
    }

    memcpy((void *)&sector_buf[offset], (const void *)data, size);
    return sd_card_write(sd, sector_buf, sector, 1);
}

// 读取不同类型数据的接口实现
vuint8 sd_card_read_string(sd_obj_t *sd, char *str, vuint16 max_len, vuint32 sector, vuint16 offset)
{
    if (!sd || !sd->status || !str || max_len == 0 || offset >= SD_SECTOR_SIZE)
    {
        return 1;
    }

    uint8 buf[SD_SECTOR_SIZE];
    if (sd_card_read(sd, buf, sector, 1) != 0)
    {
        return 1;
    }

    vuint16 len = SD_SECTOR_SIZE - offset;
    if (len > max_len - 1)
    {
        len = max_len - 1;
    }

    memcpy((void *)str, (const void *)&buf[offset], len);
    str[len] = '\0';
    return 0;
}

vuint8 sd_card_read_uint8(sd_obj_t *sd, uint8 *data, vuint32 sector, vuint16 offset)
{
    if (!sd || !sd->status || !data || offset >= SD_SECTOR_SIZE)
    {
        return 1;
    }

    uint8 buf[SD_SECTOR_SIZE];
    if (sd_card_read(sd, buf, sector, 1) != 0)
    {
        return 1;
    }

    *data = buf[offset];
    return 0;
}

vuint8 sd_card_read_uint16(sd_obj_t *sd, vuint16 *data, vuint32 sector, vuint16 offset)
{
    if (!sd || !sd->status || !data || offset + 1 >= SD_SECTOR_SIZE)
    {
        return 1;
    }

    uint8 buf[SD_SECTOR_SIZE];
    if (sd_card_read(sd, buf, sector, 1) != 0)
    {
        return 1;
    }

    *data = (vuint16)buf[offset] | ((vuint16)buf[offset + 1] << 8);
    return 0;
}

vuint8 sd_card_read_uint32(sd_obj_t *sd, vuint32 *data, vuint32 sector, vuint16 offset)
{
    if (!sd || !sd->status || !data || offset + 3 >= SD_SECTOR_SIZE)
    {
        return 1;
    }

    uint8 buf[SD_SECTOR_SIZE];
    if (sd_card_read(sd, buf, sector, 1) != 0)
    {
        return 1;
    }

    *data = (vuint32)buf[offset] |
            ((vuint32)buf[offset + 1] << 8) |
            ((vuint32)buf[offset + 2] << 16) |
            ((vuint32)buf[offset + 3] << 24);
    return 0;
}

vuint8 sd_card_read_int8(sd_obj_t *sd, vint8 *data, vuint32 sector, vuint16 offset)
{
    if (!sd || !sd->status || !data)
    {
        return 1;
    }
    return sd_card_read_uint8(sd, (uint8 *)data, sector, offset);
}

vuint8 sd_card_read_int16(sd_obj_t *sd, vint16 *data, vuint32 sector, vuint16 offset)
{
    if (!sd || !sd->status || !data)
    {
        return 1;
    }
    return sd_card_read_uint16(sd, (vuint16 *)data, sector, offset);
}

vuint8 sd_card_read_int32(sd_obj_t *sd, vint32 *data, vuint32 sector, vuint16 offset)
{
    if (!sd || !sd->status || !data)
    {
        return 1;
    }
    return sd_card_read_uint32(sd, (vuint32 *)data, sector, offset);
}

vuint8 sd_card_read_float(sd_obj_t *sd, float *data, vuint32 sector, vuint16 offset)
{
    if (!sd || !sd->status || !data || offset + 3 >= SD_SECTOR_SIZE)
    {
        return 1;
    }

    uint8 buf[SD_SECTOR_SIZE];
    if (sd_card_read(sd, buf, sector, 1) != 0)
    {
        return 1;
    }

    uint8 *p = (uint8 *)data;
    p[0] = buf[offset];
    p[1] = buf[offset + 1];
    p[2] = buf[offset + 2];
    p[3] = buf[offset + 3];
    return 0;
}

vuint8 sd_card_read_buffer(sd_obj_t *sd, uint8 *buf, vuint16 len, vuint32 sector, vuint16 offset)
{
    if (!sd || !sd->status || !buf || len == 0 || offset >= SD_SECTOR_SIZE)
    {
        return 1;
    }

    uint8 sector_buf[SD_SECTOR_SIZE];
    if (sd_card_read(sd, sector_buf, sector, 1) != 0)
    {
        return 1;
    }

    if (offset + len > SD_SECTOR_SIZE)
    {
        len = SD_SECTOR_SIZE - offset;
    }

    memcpy((void *)buf, (const void *)&sector_buf[offset], len);
    return 0;
}

vuint8 sd_card_read_struct(sd_obj_t *sd, void *data, vuint16 size, vuint32 sector, vuint16 offset)
{
    if (!sd || !sd->status || !data || size == 0 || offset >= SD_SECTOR_SIZE)
    {
        return 1;
    }

    uint8 sector_buf[SD_SECTOR_SIZE];
    if (sd_card_read(sd, sector_buf, sector, 1) != 0)
    {
        return 1;
    }

    if (offset + size > SD_SECTOR_SIZE)
    {
        size = SD_SECTOR_SIZE - offset;
    }

    memcpy((void *)data, (const void *)&sector_buf[offset], size);
    return 0;
}

vuint8 sd_card_write_array2d(sd_obj_t *sd, const void *array, vuint16 rows, vuint16 cols, vuint16 element_size, vuint32 start_sector, vuint16 offset)
{
    if (!sd || !sd->status || !array || rows == 0 || cols == 0 || element_size == 0)
    {
        return 1;
    }

    vuint32 total_size = (vuint32)rows * (vuint32)cols * (vuint32)element_size;
    const uint8 *src = (const uint8 *)array;
    vuint32 current_sector = start_sector;
    vuint16 current_offset = offset;
    vuint32 remaining = total_size;

    while (remaining > 0)
    {
        uint8 sector_buf[SD_SECTOR_SIZE];
        
        // 读取当前扇区
        if (sd_card_read(sd, sector_buf, current_sector, 1) != 0)
        {
            return 1;
        }

        // 计算本次写入的数据量
        vuint16 write_len = SD_SECTOR_SIZE - current_offset;
        if (write_len > remaining)
        {
            write_len = (vuint16)remaining;
        }

        // 复制数据到扇区缓冲区
        memcpy((void *)&sector_buf[current_offset], (const void *)src, write_len);

        // 写回扇区
        if (sd_card_write(sd, sector_buf, current_sector, 1) != 0)
        {
            return 1;
        }

        // 更新位置
        src += write_len;
        remaining -= write_len;
        current_offset += write_len;

        // 如果当前扇区写满了，移动到下一个扇区
        if (current_offset >= SD_SECTOR_SIZE)
        {
            current_sector++;
            current_offset = 0;
        }
    }

    return 0;
}

vuint8 sd_card_read_array2d(sd_obj_t *sd, void *array, vuint16 rows, vuint16 cols, vuint16 element_size, vuint32 start_sector, vuint16 offset)
{
    if (!sd || !sd->status || !array || rows == 0 || cols == 0 || element_size == 0)
    {
        return 1;
    }

    vuint32 total_size = (vuint32)rows * (vuint32)cols * (vuint32)element_size;
    uint8 *dst = (uint8 *)array;
    vuint32 current_sector = start_sector;
    vuint16 current_offset = offset;
    vuint32 remaining = total_size;

    while (remaining > 0)
    {
        uint8 sector_buf[SD_SECTOR_SIZE];
        
        // 读取当前扇区
        if (sd_card_read(sd, sector_buf, current_sector, 1) != 0)
        {
            return 1;
        }

        // 计算本次读取的数据量
        vuint16 read_len = SD_SECTOR_SIZE - current_offset;
        if (read_len > remaining)
        {
            read_len = (vuint16)remaining;
        }

        // 从扇区缓冲区复制数据
        memcpy((void *)dst, (const void *)&sector_buf[current_offset], read_len);

        // 更新位置
        dst += read_len;
        remaining -= read_len;
        current_offset += read_len;

        // 如果当前扇区读完了，移动到下一个扇区
        if (current_offset >= SD_SECTOR_SIZE)
        {
            current_sector++;
            current_offset = 0;
        }
    }

    return 0;
}
