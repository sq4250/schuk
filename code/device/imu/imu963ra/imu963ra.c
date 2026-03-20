#include "imu963ra.h"
#include "imu.h"
#include "system/log/system_log.h"
#include "zf_driver_delay.h"
#include "zf_driver_spi.h"
#include "zf_driver_gpio.h"
#include "phys_const.h"
#include <string.h>

static void imu963ra_cs_control(const imu963ra_obj_t *imu, vuint8 level)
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

static void imu963ra_write_register(const imu963ra_obj_t *imu, vuint8 reg, vuint8 data)
{
    imu963ra_cs_control(imu, 0);
    spi_write_8bit_register(imu->spi, reg | IMU963RA_SPI_W, data);
    imu963ra_cs_control(imu, 1);
}

static vuint8 imu963ra_read_register(const imu963ra_obj_t *imu, vuint8 reg)
{
    vuint8 data = 0;
    imu963ra_cs_control(imu, 0);
    data = spi_read_8bit_register(imu->spi, reg | IMU963RA_SPI_R);
    imu963ra_cs_control(imu, 1);
    return data;
}

static void imu963ra_read_registers(const imu963ra_obj_t *imu, vuint8 reg, vuint8 *data, vuint32 len)
{
    imu963ra_cs_control(imu, 0);
    spi_read_8bit_registers(imu->spi, reg | IMU963RA_SPI_R, (uint8 *)data, len);
    imu963ra_cs_control(imu, 1);
}

static vuint8 imu963ra_write_mag_register(const imu963ra_obj_t *imu, vuint8 addr, vuint8 reg, vuint8 data)
{
    vuint16 timeout_count = 0;

    addr = addr << 1;
    imu963ra_write_register(imu, IMU963RA_SLV0_CONFIG, 0x00);
    imu963ra_write_register(imu, IMU963RA_SLV0_ADD, addr | 0);
    imu963ra_write_register(imu, IMU963RA_SLV0_SUBADD, reg);
    imu963ra_write_register(imu, IMU963RA_DATAWRITE_SLV0, data);
    imu963ra_write_register(imu, IMU963RA_MASTER_CONFIG, 0x4C);

    while (0 == (0x80 & imu963ra_read_register(imu, IMU963RA_STATUS_MASTER)))
    {
        if (IMU963RA_TIMEOUT_COUNT < timeout_count++)
        {
            return 1;
        }
        system_delay_ms(2);
    }
    return 0;
}

static vuint8 imu963ra_read_mag_register(const imu963ra_obj_t *imu, vuint8 addr, vuint8 reg)
{
    vuint16 timeout_count = 0;

    addr = addr << 1;
    imu963ra_write_register(imu, IMU963RA_SLV0_ADD, addr | 1);
    imu963ra_write_register(imu, IMU963RA_SLV0_SUBADD, reg);
    imu963ra_write_register(imu, IMU963RA_SLV0_CONFIG, 0x01);
    imu963ra_write_register(imu, IMU963RA_MASTER_CONFIG, 0x4C);

    while (0 == (0x01 & imu963ra_read_register(imu, IMU963RA_STATUS_MASTER)))
    {
        if (IMU963RA_TIMEOUT_COUNT < timeout_count++)
        {
            break;
        }
        system_delay_ms(2);
    }

    return imu963ra_read_register(imu, IMU963RA_SENSOR_HUB_1);
}

static void imu963ra_connect_mag(const imu963ra_obj_t *imu, vuint8 addr, vuint8 reg)
{
    addr = addr << 1;
    imu963ra_write_register(imu, IMU963RA_SLV0_ADD, addr | 1);
    imu963ra_write_register(imu, IMU963RA_SLV0_SUBADD, reg);
    imu963ra_write_register(imu, IMU963RA_SLV0_CONFIG, 0x06);
    imu963ra_write_register(imu, IMU963RA_MASTER_CONFIG, 0x6C);
}

static vuint8 imu963ra_acc_gyro_self_check(const imu963ra_obj_t *imu)
{
    vuint8 dat = 0;
    vuint16 timeout_count = 0;

    while (0x6B != dat)
    {
        if (IMU963RA_TIMEOUT_COUNT < timeout_count++)
        {
            return 1;
        }
        dat = imu963ra_read_register(imu, IMU963RA_WHO_AM_I);
        system_delay_ms(10);
    }
    return 0;
}

static vuint8 imu963ra_mag_self_check(const imu963ra_obj_t *imu)
{
    vuint8 dat = 0;
    vuint16 timeout_count = 0;

    while (0xFF != dat)
    {
        if (IMU963RA_TIMEOUT_COUNT < timeout_count++)
        {
            return 1;
        }
        dat = imu963ra_read_mag_register(imu, IMU963RA_MAG_ADDR, IMU963RA_MAG_CHIP_ID);
        system_delay_ms(10);
    }
    return 0;
}

imu963ra_obj_t imu_imu963ra_init(spi_index_enum spi, spi_sck_pin_enum sck, spi_mosi_pin_enum mosi, spi_miso_pin_enum miso, gpio_pin_enum cs, imu963ra_acc_sample_config acc_range, imu963ra_gyro_sample_config gyro_range, imu963ra_mag_sample_config mag_range)
{
    imu963ra_obj_t imu;
    memset(&imu, 0, sizeof(imu));

    imu.spi = spi;
    imu.sck = sck;
    imu.mosi = mosi;
    imu.miso = miso;
    imu.cs = cs;
    imu.status = 0;

    system_delay_ms(10);

    spi_init(imu.spi, IMU963RA_SPI_MODE, IMU963RA_SPI_SPEED, imu.sck, imu.mosi, imu.miso, SPI_CS_NULL);
    gpio_init(imu.cs, GPO, GPIO_LOW, GPO_PUSH_PULL);

    imu963ra_write_register(&imu, IMU963RA_FUNC_CFG_ACCESS, 0x00);
    imu963ra_write_register(&imu, IMU963RA_CTRL3_C, 0x01);
    system_delay_ms(2);
    imu963ra_write_register(&imu, IMU963RA_FUNC_CFG_ACCESS, 0x00);

    if (imu963ra_acc_gyro_self_check(&imu))
    {
        zf_log(0, "IMU963RA acc and gyro self check error.");
        return imu;
    }

    imu963ra_write_register(&imu, IMU963RA_INT1_CTRL, 0x03);

    switch (acc_range)
    {
    case IMU963RA_ACC_SAMPLE_SGN_2G:
        imu963ra_write_register(&imu, IMU963RA_CTRL1_XL, 0x30);
        imu.transition_factor[0] = 16393.0f;
        break;
    case IMU963RA_ACC_SAMPLE_SGN_4G:
        imu963ra_write_register(&imu, IMU963RA_CTRL1_XL, 0x38);
        imu.transition_factor[0] = 8197.0f;
        break;
    case IMU963RA_ACC_SAMPLE_SGN_8G:
        imu963ra_write_register(&imu, IMU963RA_CTRL1_XL, 0x3C);
        imu.transition_factor[0] = 4098.0f;
        break;
    case IMU963RA_ACC_SAMPLE_SGN_16G:
        imu963ra_write_register(&imu, IMU963RA_CTRL1_XL, 0x34);
        imu.transition_factor[0] = 2049.0f;
        break;
    default:
        zf_log(0, "IMU963RA_ACC_SAMPLE_DEFAULT set error.");
        return imu;
    }

    switch (gyro_range)
    {
    case IMU963RA_GYRO_SAMPLE_SGN_125DPS:
        imu963ra_write_register(&imu, IMU963RA_CTRL2_G, 0x52);
        imu.transition_factor[1] = 228.6f;
        break;
    case IMU963RA_GYRO_SAMPLE_SGN_250DPS:
        imu963ra_write_register(&imu, IMU963RA_CTRL2_G, 0x50);
        imu.transition_factor[1] = 114.3f;
        break;
    case IMU963RA_GYRO_SAMPLE_SGN_500DPS:
        imu963ra_write_register(&imu, IMU963RA_CTRL2_G, 0x54);
        imu.transition_factor[1] = 57.1f;
        break;
    case IMU963RA_GYRO_SAMPLE_SGN_1000DPS:
        imu963ra_write_register(&imu, IMU963RA_CTRL2_G, 0x58);
        imu.transition_factor[1] = 28.6f;
        break;
    case IMU963RA_GYRO_SAMPLE_SGN_2000DPS:
        imu963ra_write_register(&imu, IMU963RA_CTRL2_G, 0x5C);
        imu.transition_factor[1] = 14.3f;
        break;
    case IMU963RA_GYRO_SAMPLE_SGN_4000DPS:
        imu963ra_write_register(&imu, IMU963RA_CTRL2_G, 0x51);
        imu.transition_factor[1] = 7.1f;
        break;
    default:
        zf_log(0, "IMU963RA_GYRO_SAMPLE_DEFAULT set error.");
        return imu;
    }

    imu963ra_write_register(&imu, IMU963RA_CTRL3_C, 0x44);
    imu963ra_write_register(&imu, IMU963RA_CTRL4_C, 0x02);
    imu963ra_write_register(&imu, IMU963RA_CTRL5_C, 0x00);
    imu963ra_write_register(&imu, IMU963RA_CTRL6_C, 0x00);
    imu963ra_write_register(&imu, IMU963RA_CTRL7_G, 0x00);
    imu963ra_write_register(&imu, IMU963RA_CTRL9_XL, 0x01);

    imu963ra_write_register(&imu, IMU963RA_FUNC_CFG_ACCESS, 0x40);
    imu963ra_write_register(&imu, IMU963RA_MASTER_CONFIG, 0x80);
    system_delay_ms(2);
    imu963ra_write_register(&imu, IMU963RA_MASTER_CONFIG, 0x00);
    system_delay_ms(2);

    imu963ra_write_mag_register(&imu, IMU963RA_MAG_ADDR, IMU963RA_MAG_CONTROL2, 0x80);
    system_delay_ms(2);
    imu963ra_write_mag_register(&imu, IMU963RA_MAG_ADDR, IMU963RA_MAG_CONTROL2, 0x00);
    system_delay_ms(2);

    if (imu963ra_mag_self_check(&imu))
    {
        zf_log(0, "IMU963RA mag self check error.");
        return imu;
    }

    switch (mag_range)
    {
    case IMU963RA_MAG_SAMPLE_2G:
        imu963ra_write_mag_register(&imu, IMU963RA_MAG_ADDR, IMU963RA_MAG_CONTROL1, 0x09);
        imu.transition_factor[2] = 12000.0f;
        break;
    case IMU963RA_MAG_SAMPLE_8G:
        imu963ra_write_mag_register(&imu, IMU963RA_MAG_ADDR, IMU963RA_MAG_CONTROL1, 0x19);
        imu.transition_factor[2] = 3000.0f;
        break;
    default:
        zf_log(0, "IMU963RA_MAG_SAMPLE_DEFAULT set error.");
        return imu;
    }

    imu963ra_write_mag_register(&imu, IMU963RA_MAG_ADDR, IMU963RA_MAG_FBR, 0x01);
    imu963ra_connect_mag(&imu, IMU963RA_MAG_ADDR, IMU963RA_MAG_OUTX_L);
    imu963ra_write_register(&imu, IMU963RA_FUNC_CFG_ACCESS, 0x00);

    system_delay_ms(20);

    imu.status = 1;
    return imu;
}

void imu_imu963ra_get_acc(imu963ra_obj_t *imu)
{
    if (!imu || !imu->status)
    {
        return;
    }

    vuint8 dat[6];
    imu963ra_read_registers(imu, IMU963RA_OUTX_L_A, dat, 6);
    imu->acc_x = (vint16)(((vuint16)dat[1] << 8) | dat[0]);
    imu->acc_y = (vint16)(((vuint16)dat[3] << 8) | dat[2]);
    imu->acc_z = (vint16)(((vuint16)dat[5] << 8) | dat[4]);
}

void imu_imu963ra_get_gyro(imu963ra_obj_t *imu)
{
    if (!imu || !imu->status)
    {
        return;
    }

    vuint8 dat[6];
    imu963ra_read_registers(imu, IMU963RA_OUTX_L_G, dat, 6);
    imu->gyro_x = (vint16)(((vuint16)dat[1] << 8) | dat[0]);
    imu->gyro_y = (vint16)(((vuint16)dat[3] << 8) | dat[2]);
    imu->gyro_z = (vint16)(((vuint16)dat[5] << 8) | dat[4]);
}

void imu_imu963ra_get_mag(imu963ra_obj_t *imu)
{
    if (!imu || !imu->status)
    {
        return;
    }

    vuint8 temp_status;
    vuint8 dat[6];

    imu963ra_write_register(imu, IMU963RA_FUNC_CFG_ACCESS, 0x40);
    temp_status = imu963ra_read_register(imu, IMU963RA_STATUS_MASTER);
    if (0x01 & temp_status)
    {
        imu963ra_read_registers(imu, IMU963RA_SENSOR_HUB_1, dat, 6);
        imu->mag_x = (vint16)(((vuint16)dat[1] << 8) | dat[0]);
        imu->mag_y = (vint16)(((vuint16)dat[3] << 8) | dat[2]);
        imu->mag_z = (vint16)(((vuint16)dat[5] << 8) | dat[4]);
    }
    imu963ra_write_register(imu, IMU963RA_FUNC_CFG_ACCESS, 0x00);
}

float imu_imu963ra_acc_transition(const imu963ra_obj_t *imu, vint16 acc_value)
{
    if (!imu)
    {
        return 0.0f;
    }
    return (float)(acc_value) / imu->transition_factor[0];
}

float imu_imu963ra_gyro_transition(const imu963ra_obj_t *imu, vint16 gyro_value)
{
    if (!imu)
    {
        return 0.0f;
    }
    return (float)(gyro_value) / imu->transition_factor[1];
}

float imu_imu963ra_mag_transition(const imu963ra_obj_t *imu, vint16 mag_value)
{
    if (!imu)
    {
        return 0.0f;
    }
    return (float)mag_value / imu->transition_factor[2];
}

// ============================================================================
// VTable Implementation
// ============================================================================

static void imu963ra_init_op(void *obj, spi_index_enum spi, spi_sck_pin_enum sck, spi_mosi_pin_enum mosi, spi_miso_pin_enum miso, gpio_pin_enum cs) {
    imu963ra_obj_t *sensor = (imu963ra_obj_t *)obj;
    *sensor = imu_imu963ra_init(spi, sck, mosi, miso, cs, IMU963RA_ACC_SAMPLE_SGN_8G, IMU963RA_GYRO_SAMPLE_SGN_2000DPS, IMU963RA_MAG_SAMPLE_8G);
}
static void imu963ra_get_data_op(void *obj, float *acc, float *gyro) {
    imu963ra_obj_t *sensor = (imu963ra_obj_t *)obj;
    imu_imu963ra_get_acc(sensor);
    imu_imu963ra_get_gyro(sensor);
    acc[0] = imu_imu963ra_acc_transition(sensor, sensor->acc_x) * GRAVITY_MSS;
    acc[1] = imu_imu963ra_acc_transition(sensor, sensor->acc_y) * GRAVITY_MSS;
    acc[2] = imu_imu963ra_acc_transition(sensor, sensor->acc_z) * GRAVITY_MSS;
    gyro[0] = imu_imu963ra_gyro_transition(sensor, sensor->gyro_x) * DEG_TO_RAD_F;
    gyro[1] = imu_imu963ra_gyro_transition(sensor, sensor->gyro_y) * DEG_TO_RAD_F;
    gyro[2] = imu_imu963ra_gyro_transition(sensor, sensor->gyro_z) * DEG_TO_RAD_F;
}
static vuint8 imu963ra_get_status_op(void *obj) {
    return ((imu963ra_obj_t *)obj)->status;
}
static const imu_ops_t ops_963ra = { imu963ra_init_op, imu963ra_get_data_op, imu963ra_get_status_op };

const imu_ops_t* imu963ra_get_ops(void) {
    return &ops_963ra;
}
