#include "pmw3901.h"
#include "zf_driver_delay.h"
#include "zf_driver_spi.h"
#include "zf_driver_gpio.h"
#include <string.h>

static device_handle_t *s_pmw3901_active = NULL;

// PMW3901 初始化配置序列（简化版本）
static const uint8 pmw3901_init_sequence[][2] = {
    {0x7F, 0x00},
    {0x55, 0x01},
    {0x50, 0x07},
    {0x7F, 0x0E},
    {0x43, 0x10},
    {0x48, 0x02},
    {0x7F, 0x00},
    {0x51, 0x7B},
    {0x50, 0x00},
    {0x55, 0x00},
    {0x7F, 0x0E},
    {0x43, 0x00},
    {0x48, 0x00},
    {0x7F, 0x00},
    {0x5B, 0xA0},
    {0x4E, 0xA8},
    {0x5A, 0x50},
    {0x40, 0x80},
    {0x73, 0x00},
    {0x70, 0x00},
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
    system_delay_us(1);

    spi_write_8bit_register(sensor->spi, reg | 0x80, data);

    system_delay_us(1);
    pmw3901_cs_control(sensor, 1);
    system_delay_us(50);
}

static uint8 pmw3901_read_register(const pmw3901_obj_t *sensor, uint8 reg)
{
    uint8 data;

    pmw3901_cs_control(sensor, 0);
    system_delay_us(1);

    data = spi_read_8bit_register(sensor->spi, reg & 0x7F);

    system_delay_us(1);
    pmw3901_cs_control(sensor, 1);
    system_delay_us(50);

    return data;
}

static uint8 pmw3901_self_check(const pmw3901_obj_t *sensor)
{
    uint8 product_id = 0;
    uint16 timeout_count = 0;

    do
    {
        if (PMW3901_TIMEOUT_COUNT < timeout_count++)
        {
            return 1;
        }
        product_id = pmw3901_read_register(sensor, PMW3901_REG_PRODUCT_ID);
        system_delay_ms(1);
    } while (PMW3901_PRODUCT_ID != product_id);

    return 0;
}

static uint8 pmw3901_update_measurement(pmw3901_obj_t *sensor)
{
    if (!sensor || sensor->status != 1)
    {
        return 1;
    }

    // 改用单独读取寄存器的方式，不用 MOTION_BURST
    uint8 motion = pmw3901_read_register(sensor, PMW3901_REG_MOTION);

    // 读取 delta 值
    uint8 dx_l = pmw3901_read_register(sensor, PMW3901_REG_DELTA_X_L);
    uint8 dx_h = pmw3901_read_register(sensor, PMW3901_REG_DELTA_X_H);
    uint8 dy_l = pmw3901_read_register(sensor, PMW3901_REG_DELTA_Y_L);
    uint8 dy_h = pmw3901_read_register(sensor, PMW3901_REG_DELTA_Y_H);

    sensor->delta_x = (int16)((dx_h << 8) | dx_l);
    sensor->delta_y = (int16)((dy_h << 8) | dy_l);
    sensor->squal = pmw3901_read_register(sensor, PMW3901_REG_SQUAL);
    sensor->updated = 1;

    return 0;
}

pmw3901_obj_t pmw3901_init(spi_index_enum spi,
                           spi_sck_pin_enum sck,
                           spi_mosi_pin_enum mosi,
                           spi_miso_pin_enum miso,
                           gpio_pin_enum cs)
{
    pmw3901_obj_t sensor;
    memset(&sensor, 0, sizeof(sensor));

    sensor.spi = spi;
    sensor.sck = sck;
    sensor.mosi = mosi;
    sensor.miso = miso;
    sensor.cs = cs;
    sensor.status = 0;

    system_delay_ms(50);

    // 初始化 SPI 和 CS 引脚
    spi_init(sensor.spi, PMW3901_SPI_MODE, PMW3901_SPI_SPEED,
             sensor.sck, sensor.mosi, sensor.miso, SPI_CS_NULL);
    gpio_init(sensor.cs, GPO, GPIO_HIGH, GPO_PUSH_PULL);

    system_delay_ms(50);

    // 上电复位
    pmw3901_write_register(&sensor, PMW3901_REG_POWER_UP_RESET, 0x5A);
    system_delay_ms(50);

    // 自检
    if (pmw3901_self_check(&sensor))
    {
        sensor.status = 2;
        return sensor;
    }

    // 读取版本信息（仅用于验证）
    (void)pmw3901_read_register(&sensor, PMW3901_REG_REVISION_ID);

    // 执行初始化序列
    uint32 seq_len = sizeof(pmw3901_init_sequence) / sizeof(pmw3901_init_sequence[0]);
    for (uint32 i = 0; i < seq_len; i++)
    {
        pmw3901_write_register(&sensor,
                              pmw3901_init_sequence[i][0],
                              pmw3901_init_sequence[i][1]);
        system_delay_us(10);
    }

    system_delay_ms(100);  // 增加延时，等待传感器稳定

    // 配置运动检测阈值（降低阈值，提高灵敏度）
    pmw3901_write_register(&sensor, 0x7F, 0x00);  // 切换到 bank 0
    pmw3901_write_register(&sensor, 0x60, 0x00);  // 降低运动检测阈值
    pmw3901_write_register(&sensor, 0x7F, 0x00);  // 确保在 bank 0

    // 清除初始状态 - 读取一次数据
    pmw3901_read_register(&sensor, PMW3901_REG_MOTION);
    pmw3901_read_register(&sensor, PMW3901_REG_DELTA_X_L);
    pmw3901_read_register(&sensor, PMW3901_REG_DELTA_X_H);
    pmw3901_read_register(&sensor, PMW3901_REG_DELTA_Y_L);
    pmw3901_read_register(&sensor, PMW3901_REG_DELTA_Y_H);

    sensor.status = 1;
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
    if (sensor->status != 1)
    {
        return;
    }

    s_pmw3901_active = handle;
    (void)pmw3901_update_measurement(sensor);
}

pmw3901_data_t pmw3901_read(device_handle_t *handle, uint8 *updated)
{
    pmw3901_obj_t *sensor = NULL;
    pmw3901_data_t data = {0};

    if ((NULL == handle) || (NULL == handle->device) || (handle->type != DEVICE_PMW3901))
    {
        if (NULL != updated)
        {
            *updated = 0;
        }
        return data;
    }

    sensor = (pmw3901_obj_t *)handle->device;
    s_pmw3901_active = handle;

    if (NULL != updated)
    {
        *updated = sensor->updated;
    }

    data.delta_x = sensor->delta_x;
    data.delta_y = sensor->delta_y;
    data.delta_x = sensor->delta_x;
    data.delta_y = sensor->delta_y;
    data.squal = sensor->squal;

    sensor->updated = 0;

    return data;
}
