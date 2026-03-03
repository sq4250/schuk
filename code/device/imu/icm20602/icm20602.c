#include "icm20602.h"
#include "zf_common_debug.h"
#include "zf_driver_delay.h"
#include "zf_driver_spi.h"
#include "zf_driver_gpio.h"
#include <string.h>

static void icm20602_cs_control(const icm20602_obj_t *imu, vuint8 level)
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

static void icm20602_write_register(const icm20602_obj_t *imu, vuint8 reg, vuint8 data)
{
    icm20602_cs_control(imu, 0);
    spi_write_8bit_register(imu->spi, reg | ICM20602_SPI_W, data);
    icm20602_cs_control(imu, 1);
}

static vuint8 icm20602_read_register(const icm20602_obj_t *imu, vuint8 reg)
{
    vuint8 data = 0;
    icm20602_cs_control(imu, 0);
    data = spi_read_8bit_register(imu->spi, reg | ICM20602_SPI_R);
    icm20602_cs_control(imu, 1);
    return data;
}

static void icm20602_read_registers(const icm20602_obj_t *imu, vuint8 reg, vuint8 *data, vuint32 len)
{
    icm20602_cs_control(imu, 0);
    spi_read_8bit_registers(imu->spi, reg | ICM20602_SPI_R, data, len);
    icm20602_cs_control(imu, 1);
}

static vuint8 icm20602_self_check(const icm20602_obj_t *imu)
{
    vuint8 dat = 0;
    vuint16 timeout_count = 0;

    while (0x12 != dat)
    {
        if (ICM20602_TIMEOUT_COUNT < timeout_count++)
        {
            return 1;
        }
        dat = icm20602_read_register(imu, ICM20602_WHO_AM_I);
        system_delay_ms(10);
    }
    return 0;
}

icm20602_obj_t imu_icm20602_init(spi_index_enum spi, spi_sck_pin_enum sck, spi_mosi_pin_enum mosi, spi_miso_pin_enum miso, gpio_pin_enum cs, icm20602_acc_sample_config acc_range, icm20602_gyro_sample_config gyro_range)
{
    icm20602_obj_t imu;
    memset(&imu, 0, sizeof(imu));

    imu.spi = spi;
    imu.sck = sck;
    imu.mosi = mosi;
    imu.miso = miso;
    imu.cs = cs;
    imu.status = 0;

    system_delay_ms(10);

    spi_init(imu.spi, ICM20602_SPI_MODE, ICM20602_SPI_SPEED, imu.sck, imu.mosi, imu.miso, SPI_CS_NULL);
    gpio_init(imu.cs, GPO, GPIO_HIGH, GPO_PUSH_PULL);

    if (icm20602_self_check(&imu))
    {
        zf_log(0, "icm20602 self check error.");
        return imu;
    }

    icm20602_write_register(&imu, ICM20602_PWR_MGMT_1, 0x80);
    system_delay_ms(2);

    vuint8 val = 0x0;
    vuint16 timeout_count = 0;
    do
    {
        val = icm20602_read_register(&imu, ICM20602_PWR_MGMT_1);
        if (ICM20602_TIMEOUT_COUNT < timeout_count++)
        {
            zf_log(0, "icm20602 reset error.");
            return imu;
        }
    } while (0x41 != val);

    icm20602_write_register(&imu, ICM20602_PWR_MGMT_1, 0x01);
    icm20602_write_register(&imu, ICM20602_PWR_MGMT_2, 0x00);
    icm20602_write_register(&imu, ICM20602_CONFIG, 0x01);
    icm20602_write_register(&imu, ICM20602_SMPLRT_DIV, 0x07);

    switch (acc_range)
    {
    case ICM20602_ACC_SAMPLE_SGN_2G:
        icm20602_write_register(&imu, ICM20602_ACCEL_CONFIG, 0x00);
        imu.transition_factor[0] = 16384.0f;
        break;
    case ICM20602_ACC_SAMPLE_SGN_4G:
        icm20602_write_register(&imu, ICM20602_ACCEL_CONFIG, 0x08);
        imu.transition_factor[0] = 8192.0f;
        break;
    case ICM20602_ACC_SAMPLE_SGN_8G:
        icm20602_write_register(&imu, ICM20602_ACCEL_CONFIG, 0x10);
        imu.transition_factor[0] = 4096.0f;
        break;
    case ICM20602_ACC_SAMPLE_SGN_16G:
        icm20602_write_register(&imu, ICM20602_ACCEL_CONFIG, 0x18);
        imu.transition_factor[0] = 2048.0f;
        break;
    default:
        zf_log(0, "ICM20602_ACC_SAMPLE_DEFAULT set error.");
        return imu;
    }

    switch (gyro_range)
    {
    case ICM20602_GYRO_SAMPLE_SGN_250DPS:
        icm20602_write_register(&imu, ICM20602_GYRO_CONFIG, 0x00);
        imu.transition_factor[1] = 131.0f;
        break;
    case ICM20602_GYRO_SAMPLE_SGN_500DPS:
        icm20602_write_register(&imu, ICM20602_GYRO_CONFIG, 0x08);
        imu.transition_factor[1] = 65.5f;
        break;
    case ICM20602_GYRO_SAMPLE_SGN_1000DPS:
        icm20602_write_register(&imu, ICM20602_GYRO_CONFIG, 0x10);
        imu.transition_factor[1] = 32.8f;
        break;
    case ICM20602_GYRO_SAMPLE_SGN_2000DPS:
        icm20602_write_register(&imu, ICM20602_GYRO_CONFIG, 0x18);
        imu.transition_factor[1] = 16.4f;
        break;
    default:
        zf_log(0, "ICM20602_GYRO_SAMPLE_DEFAULT set error.");
        return imu;
    }

    icm20602_write_register(&imu, ICM20602_ACCEL_CONFIG_2, 0x03);

    imu.status = 1;
    return imu;
}

void imu_icm20602_get_acc(icm20602_obj_t *imu)
{
    if (!imu || !imu->status)
    {
        return;
    }

    vuint8 dat[6];
    icm20602_read_registers(imu, ICM20602_ACCEL_XOUT_H, dat, 6);
    imu->acc_x = (vint16)(((vuint16)dat[0] << 8) | dat[1]);
    imu->acc_y = (vint16)(((vuint16)dat[2] << 8) | dat[3]);
    imu->acc_z = (vint16)(((vuint16)dat[4] << 8) | dat[5]);
}

void imu_icm20602_get_gyro(icm20602_obj_t *imu)
{
    if (!imu || !imu->status)
    {
        return;
    }

    vuint8 dat[6];
    icm20602_read_registers(imu, ICM20602_GYRO_XOUT_H, dat, 6);
    imu->gyro_x = (vint16)(((vuint16)dat[0] << 8) | dat[1]);
    imu->gyro_y = (vint16)(((vuint16)dat[2] << 8) | dat[3]);
    imu->gyro_z = (vint16)(((vuint16)dat[4] << 8) | dat[5]);
}

float imu_icm20602_acc_transition(const icm20602_obj_t *imu, vint16 acc_value)
{
    if (!imu)
    {
        return 0.0f;
    }
    return (float)(acc_value) / imu->transition_factor[0];
}

float imu_icm20602_gyro_transition(const icm20602_obj_t *imu, vint16 gyro_value)
{
    if (!imu)
    {
        return 0.0f;
    }
    return (float)(gyro_value) / imu->transition_factor[1];
}

