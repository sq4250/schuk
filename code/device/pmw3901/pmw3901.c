#include "pmw3901.h"
#include "zf_driver_delay.h"
#include "zf_driver_spi.h"
#include "zf_driver_gpio.h"
#include <string.h>

static pmw3901_data_t s_pmw3901_data = {0};

#define PMW3901_TSRAD_US              (35U)
#define PMW3901_TSRW_US               (20U)
#define PMW3901_TSRAD_SETUP_US        (1U)
#define PMW3901_TSCLK_NCS_WRITE_US    (35U)

static const uint8 pmw3901_init_sequence[][2] = {
    {0x7F, 0x00},
    {0x61, 0xAD},
    {0x7F, 0x03},
    {0x40, 0x00},
    {0x7F, 0x05},
    {0x41, 0xB3},
    {0x43, 0xF1},
    {0x45, 0x14},
    {0x5B, 0x32},
    {0x5F, 0x34},
    {0x7B, 0x08},
    {0x7F, 0x06},
    {0x44, 0x1B},
    {0x40, 0xBF},
    {0x4E, 0x3F},
    {0x7F, 0x08},
    {0x65, 0x20},
    {0x6A, 0x18},
    {0x7F, 0x09},
    {0x4F, 0xAF},
    {0x5F, 0x40},
    {0x48, 0x80},
    {0x49, 0x80},
    {0x57, 0x77},
    {0x60, 0x78},
    {0x61, 0x78},
    {0x62, 0x08},
    {0x63, 0x50},
    {0x7F, 0x0A},
    {0x45, 0x60},
    {0x7F, 0x00},
    {0x4D, 0x11},
    {0x55, 0x80},
    {0x74, 0x1F},
    {0x75, 0x1F},
    {0x4A, 0x78},
    {0x4B, 0x78},
    {0x44, 0x08},
    {0x45, 0x50},
    {0x64, 0xFF},
    {0x65, 0x1F},
    {0x7F, 0x14},
    {0x65, 0x60},
    {0x66, 0x08},
    {0x63, 0x78},
    {0x7F, 0x15},
    {0x48, 0x58},
    {0x7F, 0x07},
    {0x41, 0x0D},
    {0x43, 0x14},
    {0x4B, 0x0E},
    {0x45, 0x0F},
    {0x44, 0x42},
    {0x4C, 0x80},
    {0x7F, 0x10},
    {0x5B, 0x02},
    {0x7F, 0x07},
    {0x40, 0x41},
    {0x70, 0x00},
    {0x32, 0x44},
    {0x7F, 0x07},
    {0x40, 0x40},
    {0x7F, 0x06},
    {0x62, 0xF0},
    {0x63, 0x00},
    {0x7F, 0x0D},
    {0x48, 0xC0},
    {0x6F, 0xD5},
    {0x7F, 0x00},
    {0x5B, 0xA0},
    {0x4E, 0xA8},
    {0x5A, 0x50},
    {0x40, 0x80},
};

static void pmw3901_cs_control(const pmw3901_obj_t *sensor, uint8 level)
{
    if (level)
    {
        gpio_high(sensor->cs);
    }
    else
    {
        gpio_low(sensor->cs);
    }
}

static void pmw3901_write_register(const pmw3901_obj_t *sensor, uint8 reg, uint8 data)
{
    pmw3901_cs_control(sensor, 0);
    system_delay_us(PMW3901_TSRAD_SETUP_US);

    spi_write_8bit(sensor->spi, reg | 0x80);
    spi_write_8bit(sensor->spi, data);

    system_delay_us(PMW3901_TSCLK_NCS_WRITE_US);
    pmw3901_cs_control(sensor, 1);
    system_delay_us(PMW3901_TSRW_US);
}

static uint8 pmw3901_read_register(const pmw3901_obj_t *sensor, uint8 reg)
{
    uint8 data;

    pmw3901_cs_control(sensor, 0);
    system_delay_us(PMW3901_TSRAD_SETUP_US);

    spi_write_8bit(sensor->spi, reg & 0x7F);
    system_delay_us(PMW3901_TSRAD_US);
    data = spi_read_8bit(sensor->spi);

    system_delay_us(PMW3901_TSRAD_SETUP_US);
    pmw3901_cs_control(sensor, 1);
    system_delay_us(PMW3901_TSRW_US);

    return data;
}

static uint8 pmw3901_self_check(const pmw3901_obj_t *sensor)
{
    uint8 product_id = 0;
    uint8 inverse_product_id = 0;
    uint16 timeout_count = 0;

    do
    {
        if (PMW3901_TIMEOUT_COUNT < timeout_count++)
        {
            return 1;
        }
        product_id = pmw3901_read_register(sensor, PMW3901_REG_PRODUCT_ID);
        inverse_product_id = pmw3901_read_register(sensor, PMW3901_REG_INVERSE_PRODUCT_ID);
        system_delay_ms(1);
    } while ((PMW3901_PRODUCT_ID != product_id) || (0xB6U != inverse_product_id));

    return 0;
}

static uint8 pmw3901_update_measurement(const pmw3901_obj_t *sensor)
{
    uint8 dx_l;
    uint8 dx_h;
    uint8 dy_l;
    uint8 dy_h;

    if ((NULL == sensor) || (s_pmw3901_data.status != 1))
    {
        return 1;
    }

    // Runtime data registers are in bank 0. The init table ends in bank 6,
    // so force the page back before every measurement snapshot.
    pmw3901_write_register(sensor, 0x7F, 0x00);

    (void)pmw3901_read_register(sensor, PMW3901_REG_MOTION);

    dx_l = pmw3901_read_register(sensor, PMW3901_REG_DELTA_X_L);
    dx_h = pmw3901_read_register(sensor, PMW3901_REG_DELTA_X_H);
    dy_l = pmw3901_read_register(sensor, PMW3901_REG_DELTA_Y_L);
    dy_h = pmw3901_read_register(sensor, PMW3901_REG_DELTA_Y_H);

    s_pmw3901_data.delta_x = (int16)((dx_h << 8) | dx_l);
    s_pmw3901_data.delta_y = (int16)((dy_h << 8) | dy_l);
    s_pmw3901_data.total_x += s_pmw3901_data.delta_x;
    s_pmw3901_data.total_y += s_pmw3901_data.delta_y;

    s_pmw3901_data.squal = pmw3901_read_register(sensor, PMW3901_REG_SQUAL);
    s_pmw3901_data.updated = 1;

    return 0;
}

pmw3901_obj_t pmw3901_init(spi_index_enum spi,
                           spi_sck_pin_enum sck,
                           spi_mosi_pin_enum mosi,
                           spi_miso_pin_enum miso,
                           gpio_pin_enum cs)
{
    pmw3901_obj_t sensor;
    uint32 seq_len;

    memset(&sensor, 0, sizeof(sensor));
    memset(&s_pmw3901_data, 0, sizeof(s_pmw3901_data));

    sensor.spi = spi;
    sensor.sck = sck;
    sensor.mosi = mosi;
    sensor.miso = miso;
    sensor.cs = cs;
    s_pmw3901_data.status = 0;

    system_delay_ms(50);

    spi_init(sensor.spi, PMW3901_SPI_MODE, PMW3901_SPI_SPEED,
             sensor.sck, sensor.mosi, sensor.miso, SPI_CS_NULL);
    gpio_init(sensor.cs, GPO, GPIO_HIGH, GPO_PUSH_PULL);

    system_delay_ms(50);

    pmw3901_write_register(&sensor, PMW3901_REG_POWER_UP_RESET, 0x5A);
    system_delay_ms(50);

    if (pmw3901_self_check(&sensor))
    {
        s_pmw3901_data.status = 2;
        return sensor;
    }

    (void)pmw3901_read_register(&sensor, PMW3901_REG_REVISION_ID);

    seq_len = sizeof(pmw3901_init_sequence) / sizeof(pmw3901_init_sequence[0]);
    for (uint32 i = 0; i < seq_len; i++)
    {
        pmw3901_write_register(&sensor,
                               pmw3901_init_sequence[i][0],
                               pmw3901_init_sequence[i][1]);
        system_delay_us(10);
        if ((pmw3901_init_sequence[i][0] == 0x70U) && (pmw3901_init_sequence[i][1] == 0x00U))
        {
            system_delay_ms(100);
        }
    }

    // Return to the runtime register bank after applying the vendor init table.
    pmw3901_write_register(&sensor, 0x7F, 0x00);

    pmw3901_read_register(&sensor, PMW3901_REG_MOTION);
    pmw3901_read_register(&sensor, PMW3901_REG_DELTA_X_L);
    pmw3901_read_register(&sensor, PMW3901_REG_DELTA_X_H);
    pmw3901_read_register(&sensor, PMW3901_REG_DELTA_Y_L);
    pmw3901_read_register(&sensor, PMW3901_REG_DELTA_Y_H);

    s_pmw3901_data.status = 1;
    return sensor;
}

void pmw3901_update(device_handle_t *handle)
{
    pmw3901_obj_t *sensor = NULL;

    if ((NULL == handle) || (NULL == handle->device) || (handle->type != DEVICE_PMW3901))
    {
        return;
    }

    sensor = (pmw3901_obj_t *)handle->device;
    if (s_pmw3901_data.status != 1)
    {
        return;
    }

    (void)pmw3901_update_measurement(sensor);
}

pmw3901_data_t pmw3901_read(device_handle_t *handle, uint8 *updated)
{
    pmw3901_data_t data = {0};

    if ((NULL == handle) || (NULL == handle->device) || (handle->type != DEVICE_PMW3901))
    {
        if (NULL != updated)
        {
            *updated = 0;
        }
        return data;
    }

    if (NULL != updated)
    {
        *updated = s_pmw3901_data.updated;
    }

    data = s_pmw3901_data;

    s_pmw3901_data.updated = 0;

    return data;
}

void pmw3901_reset_total(device_handle_t *handle)
{
    if ((NULL == handle) || (NULL == handle->device) || (handle->type != DEVICE_PMW3901))
    {
        return;
    }

    s_pmw3901_data.total_x = 0;
    s_pmw3901_data.total_y = 0;
}
