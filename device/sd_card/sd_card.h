#ifndef _DEVICE_SD_CARD_H_
#define _DEVICE_SD_CARD_H_

#include "zf_common_typedef.h"
#include "zf_driver_gpio.h"
#include "zf_driver_spi.h"

#define SD_SPI_MODE (SPI_MODE3)
#define SD_SPI_BAUD_LOW (28000U)
#define SD_SPI_BAUD_HIGH (36000000U)

#define SD_SECTOR_SIZE (512U)

// SD卡驱动配置参数
#define SD_READY_TIMEOUT (0xFFFFFFU)
#define SD_CMD_RETRY (0x1FU)

// SD卡命令定义
#define SD_CMD0 (0)
#define SD_CMD1 (1)
#define SD_CMD8 (8)
#define SD_CMD9 (9)
#define SD_CMD12 (12)
#define SD_CMD16 (16)
#define SD_CMD17 (17)
#define SD_CMD18 (18)
#define SD_CMD23 (23)
#define SD_CMD24 (24)
#define SD_CMD25 (25)
#define SD_CMD41 (41)
#define SD_CMD55 (55)
#define SD_CMD58 (58)

// SD卡数据令牌
#define SD_TOKEN_SINGLE (0xFE)
#define SD_TOKEN_MULTI (0xFC)
#define SD_TOKEN_STOP (0xFD)

#define SD_TYPE_ERR (0x00)
#define SD_TYPE_MMC (0x01)
#define SD_TYPE_V1 (0x02)
#define SD_TYPE_V2 (0x04)
#define SD_TYPE_V2HC (0x06)

#define MSD_RESPONSE_NO_ERROR (0x00)
#define MSD_RESPONSE_FAILURE (0x01)

typedef struct
{
    spi_index_enum spi;
    spi_sck_pin_enum sck;
    spi_mosi_pin_enum mosi;
    spi_miso_pin_enum miso;
    gpio_pin_enum cs;
    vuint8 type;
    vuint8 status; // 0: 未初始化, 1: 已初始化
} sd_obj_t;

#ifdef __cplusplus
extern "C"
{
#endif

    // 基础接口
    sd_obj_t sd_card_init(spi_index_enum spi, spi_sck_pin_enum sck, spi_mosi_pin_enum mosi, spi_miso_pin_enum miso, gpio_pin_enum cs);
    vuint8 sd_card_read(sd_obj_t *sd, vuint8 *buf, vuint32 sector, vuint8 count);
    vuint8 sd_card_write(sd_obj_t *sd, const vuint8 *buf, vuint32 sector, vuint8 count);
    vuint32 sd_card_get_sector_count(sd_obj_t *sd);
    vuint8 sd_card_get_type(const sd_obj_t *sd);

    // 写入不同类型数据的接口
    // 返回值: 0-成功, 非0-失败
    vuint8 sd_card_write_string(sd_obj_t *sd, const char *str, vuint32 sector);
    vuint8 sd_card_write_uint8(sd_obj_t *sd, vuint8 data, vuint32 sector, vuint16 offset);
    vuint8 sd_card_write_uint16(sd_obj_t *sd, vuint16 data, vuint32 sector, vuint16 offset);
    vuint8 sd_card_write_uint32(sd_obj_t *sd, vuint32 data, vuint32 sector, vuint16 offset);
    vuint8 sd_card_write_int8(sd_obj_t *sd, vint8 data, vuint32 sector, vuint16 offset);
    vuint8 sd_card_write_int16(sd_obj_t *sd, vint16 data, vuint32 sector, vuint16 offset);
    vuint8 sd_card_write_int32(sd_obj_t *sd, vint32 data, vuint32 sector, vuint16 offset);
    vuint8 sd_card_write_float(sd_obj_t *sd, float data, vuint32 sector, vuint16 offset);
    vuint8 sd_card_write_buffer(sd_obj_t *sd, const vuint8 *buf, vuint16 len, vuint32 sector, vuint16 offset);
    vuint8 sd_card_write_struct(sd_obj_t *sd, const void *data, vuint16 size, vuint32 sector, vuint16 offset);
    vuint8 sd_card_write_array2d(sd_obj_t *sd, const void *array, vuint16 rows, vuint16 cols, vuint16 element_size, vuint32 start_sector, vuint16 offset);

    // 读取不同类型数据的接口
    vuint8 sd_card_read_string(sd_obj_t *sd, char *str, vuint16 max_len, vuint32 sector, vuint16 offset);
    vuint8 sd_card_read_uint8(sd_obj_t *sd, vuint8 *data, vuint32 sector, vuint16 offset);
    vuint8 sd_card_read_uint16(sd_obj_t *sd, vuint16 *data, vuint32 sector, vuint16 offset);
    vuint8 sd_card_read_uint32(sd_obj_t *sd, vuint32 *data, vuint32 sector, vuint16 offset);
    vuint8 sd_card_read_int8(sd_obj_t *sd, vint8 *data, vuint32 sector, vuint16 offset);
    vuint8 sd_card_read_int16(sd_obj_t *sd, vint16 *data, vuint32 sector, vuint16 offset);
    vuint8 sd_card_read_int32(sd_obj_t *sd, vint32 *data, vuint32 sector, vuint16 offset);
    vuint8 sd_card_read_float(sd_obj_t *sd, float *data, vuint32 sector, vuint16 offset);
    vuint8 sd_card_read_buffer(sd_obj_t *sd, vuint8 *buf, vuint16 len, vuint32 sector, vuint16 offset);
    vuint8 sd_card_read_struct(sd_obj_t *sd, void *data, vuint16 size, vuint32 sector, vuint16 offset);
    vuint8 sd_card_read_array2d(sd_obj_t *sd, void *array, vuint16 rows, vuint16 cols, vuint16 element_size, vuint32 start_sector, vuint16 offset);

#ifdef __cplusplus
}
#endif

#endif