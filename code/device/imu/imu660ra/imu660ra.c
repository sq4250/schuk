#include "imu660ra.h"
#include "imu.h"
#include "system/log/system_log.h"
#include "zf_driver_delay.h"
#include "zf_driver_spi.h"
#include "zf_driver_gpio.h"
#include "zf_device_config.h"
#include "phys_const.h"
#include <string.h>

static void imu660ra_cs_control(const imu660ra_obj_t *imu, vuint8 level)
{
    if (level)
    {
        gpio_high(imu->cs);
    }
    else
    {
        gpio_low(imu->cs);
    }
}

static void imu660ra_write_register(const imu660ra_obj_t *imu, vuint8 reg, vuint8 data)
{
    imu660ra_cs_control(imu, 0);
    spi_write_8bit_register(imu->spi, reg | IMU660RA_SPI_W, data);
    imu660ra_cs_control(imu, 1);
}

static void imu660ra_write_registers(const imu660ra_obj_t *imu, vuint8 reg, const vuint8 *data, vuint32 len)
{
    imu660ra_cs_control(imu, 0);
    spi_write_8bit_registers(imu->spi, reg | IMU660RA_SPI_W, (const uint8 *)data, len);
    imu660ra_cs_control(imu, 1);
}

static vuint8 imu660ra_read_register(const imu660ra_obj_t *imu, vuint8 reg)
{
    vuint8 data[2];
    imu660ra_cs_control(imu, 0);
    spi_read_8bit_registers(imu->spi, reg | IMU660RA_SPI_R, (uint8 *)data, 2);
    imu660ra_cs_control(imu, 1);
    return data[1];
}

static void imu660ra_read_registers(const imu660ra_obj_t *imu, vuint8 reg, vuint8 *data, vuint32 len)
{
    vuint8 temp_data[8];
    imu660ra_cs_control(imu, 0);
    spi_read_8bit_registers(imu->spi, reg | IMU660RA_SPI_R, (uint8 *)temp_data, len + 1);
    imu660ra_cs_control(imu, 1);
    for (vuint32 i = 0; i < len; i++)
    {
        data[i] = temp_data[i + 1];
    }
}

static vuint8 imu660ra_self_check(const imu660ra_obj_t *imu)
{
    vuint8 dat = 0;
    vuint16 timeout_count = 0;
    do
    {
        if (IMU660RA_TIMEOUT_COUNT < timeout_count++)
        {
            return 1;
        }
        dat = imu660ra_read_register(imu, IMU660RA_CHIP_ID);
        system_delay_ms(1);
    } while (0x24 != dat);
    return 0;
}

imu660ra_obj_t imu_imu660ra_init(spi_index_enum spi, spi_sck_pin_enum sck, spi_mosi_pin_enum mosi, spi_miso_pin_enum miso, gpio_pin_enum cs, imu660ra_acc_sample_config acc_range, imu660ra_gyro_sample_config gyro_range, const vuint8 *config_file, vuint32 config_size)
{
    imu660ra_obj_t imu;
    memset(&imu, 0, sizeof(imu));

    imu.spi = spi;
    imu.sck = sck;
    imu.mosi = mosi;
    imu.miso = miso;
    imu.cs = cs;
    imu.status = 0;

    system_delay_ms(20);

    spi_init(imu.spi, IMU660RA_SPI_MODE, IMU660RA_SPI_SPEED, imu.sck, imu.mosi, imu.miso, SPI_CS_NULL);
    gpio_init(imu.cs, GPO, GPIO_HIGH, GPO_PUSH_PULL);
    imu660ra_read_register(&imu, IMU660RA_CHIP_ID);

    if (imu660ra_self_check(&imu))
    {
        zf_log(0, "imu660ra self check error.");
        return imu;
    }

    imu660ra_write_register(&imu, IMU660RA_PWR_CONF, 0x00);
    system_delay_ms(1);
    imu660ra_write_register(&imu, IMU660RA_INIT_CTRL, 0x00);
    
    if (config_file && config_size > 0)
    {
        imu660ra_write_registers(&imu, IMU660RA_INIT_DATA, config_file, config_size);
    }
    else
    {
        imu660ra_write_registers(&imu, IMU660RA_INIT_DATA, imu660ra_config_file, sizeof(imu660ra_config_file));
    }
    
    imu660ra_write_register(&imu, IMU660RA_INIT_CTRL, 0x01);
    system_delay_ms(20);
    
    if (1 != imu660ra_read_register(&imu, IMU660RA_INT_STA))
    {
        zf_log(0, "imu660ra init error.");
        return imu;
    }

    imu660ra_write_register(&imu, IMU660RA_PWR_CTRL, 0x0E);
    imu660ra_write_register(&imu, IMU660RA_ACC_CONF, 0xA7);
    imu660ra_write_register(&imu, IMU660RA_GYR_CONF, 0xA9);

    switch (acc_range)
    {
    case IMU660RA_ACC_SAMPLE_SGN_2G:
        imu660ra_write_register(&imu, IMU660RA_ACC_RANGE, 0x00);
        imu.transition_factor[0] = 16384.0f;
        break;
    case IMU660RA_ACC_SAMPLE_SGN_4G:
        imu660ra_write_register(&imu, IMU660RA_ACC_RANGE, 0x01);
        imu.transition_factor[0] = 8192.0f;
        break;
    case IMU660RA_ACC_SAMPLE_SGN_8G:
        imu660ra_write_register(&imu, IMU660RA_ACC_RANGE, 0x02);
        imu.transition_factor[0] = 4096.0f;
        break;
    case IMU660RA_ACC_SAMPLE_SGN_16G:
        imu660ra_write_register(&imu, IMU660RA_ACC_RANGE, 0x03);
        imu.transition_factor[0] = 2048.0f;
        break;
    default:
        zf_log(0, "IMU660RA_ACC_SAMPLE_DEFAULT set error.");
        return imu;
    }

    switch (gyro_range)
    {
    case IMU660RA_GYRO_SAMPLE_SGN_125DPS:
        imu660ra_write_register(&imu, IMU660RA_GYR_RANGE, 0x04);
        imu.transition_factor[1] = 262.4f;
        break;
    case IMU660RA_GYRO_SAMPLE_SGN_250DPS:
        imu660ra_write_register(&imu, IMU660RA_GYR_RANGE, 0x03);
        imu.transition_factor[1] = 131.2f;
        break;
    case IMU660RA_GYRO_SAMPLE_SGN_500DPS:
        imu660ra_write_register(&imu, IMU660RA_GYR_RANGE, 0x02);
        imu.transition_factor[1] = 65.6f;
        break;
    case IMU660RA_GYRO_SAMPLE_SGN_1000DPS:
        imu660ra_write_register(&imu, IMU660RA_GYR_RANGE, 0x01);
        imu.transition_factor[1] = 32.8f;
        break;
    case IMU660RA_GYRO_SAMPLE_SGN_2000DPS:
        imu660ra_write_register(&imu, IMU660RA_GYR_RANGE, 0x00);
        imu.transition_factor[1] = 16.4f;
        break;
    default:
        zf_log(0, "IMU660RA_GYRO_SAMPLE_DEFAULT set error.");
        return imu;
    }

    imu.status = 1;
    return imu;
}

void imu_imu660ra_get_acc(imu660ra_obj_t *imu)
{
    if (!imu || !imu->status)
    {
        return;
    }

    vuint8 dat[6];
    imu660ra_read_registers(imu, IMU660RA_ACC_ADDRESS, dat, 6);
    imu->acc_x = (vint16)(((vuint16)dat[1] << 8) | dat[0]);
    imu->acc_y = (vint16)(((vuint16)dat[3] << 8) | dat[2]);
    imu->acc_z = (vint16)(((vuint16)dat[5] << 8) | dat[4]);
}

void imu_imu660ra_get_gyro(imu660ra_obj_t *imu)
{
    if (!imu || !imu->status)
    {
        return;
    }

    vuint8 dat[6];
    imu660ra_read_registers(imu, IMU660RA_GYRO_ADDRESS, dat, 6);
    imu->gyro_x = (vint16)(((vuint16)dat[1] << 8) | dat[0]);
    imu->gyro_y = (vint16)(((vuint16)dat[3] << 8) | dat[2]);
    imu->gyro_z = (vint16)(((vuint16)dat[5] << 8) | dat[4]);
}

float imu_imu660ra_acc_transition(const imu660ra_obj_t *imu, vint16 acc_value)
{
    if (!imu)
    {
        return 0.0f;
    }
    return (float)(acc_value) / imu->transition_factor[0];
}

float imu_imu660ra_gyro_transition(const imu660ra_obj_t *imu, vint16 gyro_value)
{
    if (!imu)
    {
        return 0.0f;
    }
    return (float)(gyro_value) / imu->transition_factor[1];
}

// ============================================================================
// VTable Implementation
// ============================================================================
static void imu660ra_init_op(void *obj, spi_index_enum spi, spi_sck_pin_enum sck, spi_mosi_pin_enum mosi, spi_miso_pin_enum miso, gpio_pin_enum cs) {
    imu660ra_obj_t *sensor = (imu660ra_obj_t *)obj;
    *sensor = imu_imu660ra_init(spi, sck, mosi, miso, cs, IMU660RA_ACC_SAMPLE_SGN_8G, IMU660RA_GYRO_SAMPLE_SGN_2000DPS, imu660ra_config_file, sizeof(imu660ra_config_file));
}
static void imu660ra_get_data_op(void *obj, float *acc, float *gyro) {
    imu660ra_obj_t *sensor = (imu660ra_obj_t *)obj;
    imu_imu660ra_get_acc(sensor);
    imu_imu660ra_get_gyro(sensor);
    acc[0] = imu_imu660ra_acc_transition(sensor, sensor->acc_x) * GRAVITY_MSS;
    acc[1] = imu_imu660ra_acc_transition(sensor, sensor->acc_y) * GRAVITY_MSS;
    acc[2] = imu_imu660ra_acc_transition(sensor, sensor->acc_z) * GRAVITY_MSS;
    gyro[0] = imu_imu660ra_gyro_transition(sensor, sensor->gyro_x) * DEG_TO_RAD_F;
    gyro[1] = imu_imu660ra_gyro_transition(sensor, sensor->gyro_y) * DEG_TO_RAD_F;
    gyro[2] = imu_imu660ra_gyro_transition(sensor, sensor->gyro_z) * DEG_TO_RAD_F;
}
static vuint8 imu660ra_get_status_op(void *obj) {
    return ((imu660ra_obj_t *)obj)->status;
}
static const imu_ops_t ops_660ra = { imu660ra_init_op, imu660ra_get_data_op, imu660ra_get_status_op };

const imu_ops_t* imu660ra_get_ops(void) {
    return &ops_660ra;
}
