#include "icm42688.h"
#include "imu.h"
#include "system/log/system_log.h"
#include "zf_driver_delay.h"
#include "zf_driver_spi.h"
#include "zf_driver_gpio.h"
#include "phys_const.h"
#include <string.h>

static void icm42688_cs_control(const icm42688_obj_t *imu, vuint8 level)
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

static void icm42688_write_register(const icm42688_obj_t *imu, vuint8 reg, vuint8 data)
{
    icm42688_cs_control(imu, 0);
    spi_write_8bit_register(imu->spi, reg, data);
    icm42688_cs_control(imu, 1);
}

static vuint8 icm42688_read_register(const icm42688_obj_t *imu, vuint8 reg)
{
    vuint8 data = 0;
    icm42688_cs_control(imu, 0);
    data = spi_read_8bit_register(imu->spi, reg | ICM42688_SPI_R);
    icm42688_cs_control(imu, 1);
    return data;
}

static void icm42688_read_registers(const icm42688_obj_t *imu, vuint8 reg, vuint8 *data, vuint32 len)
{
    icm42688_cs_control(imu, 0);
    spi_read_8bit_registers(imu->spi, reg | ICM42688_SPI_R, (uint8 *)data, len);
    icm42688_cs_control(imu, 1);
}

static vuint8 icm42688_self_check(const icm42688_obj_t *imu)
{
    vuint8 dat = 0;
    vuint16 timeout_count = 0;

    while (0x47 != dat)
    {
        if (ICM42688_TIMEOUT_COUNT < timeout_count++)
        {
            return 1;
        }
        dat = icm42688_read_register(imu, ICM42688_WHO_AM_I);
        system_delay_ms(10);
    }
    return 0;
}

static vuint8 icm42688_set_range(icm42688_obj_t *imu, enum icm42688_afs afs, enum icm42688_aodr aodr, enum icm42688_gfs gfs, enum icm42688_godr godr)
{
    vuint8 return_state = 0;

    icm42688_write_register(imu, ICM42688_ACCEL_CONFIG0, (afs << 5) | (aodr + 1));
    icm42688_write_register(imu, ICM42688_GYRO_CONFIG0, (gfs << 5) | (godr + 1));

    switch (afs)
    {
    case ICM42688_AFS_2G:
        imu->transition_factor[0] = 16384.0f;
        break;
    case ICM42688_AFS_4G:
        imu->transition_factor[0] = 8192.0f;
        break;
    case ICM42688_AFS_8G:
        imu->transition_factor[0] = 4096.0f;
        break;
    case ICM42688_AFS_16G:
        imu->transition_factor[0] = 2048.0f;
        break;
    default:
        zf_log(0, "ICM42688_AFS set error.");
        return_state = 1;
        break;
    }

    switch (gfs)
    {
    case ICM42688_GFS_15_625DPS:
        imu->transition_factor[1] = 2097.152f;
        break;
    case ICM42688_GFS_31_25DPS:
        imu->transition_factor[1] = 1048.576f;
        break;
    case ICM42688_GFS_62_5DPS:
        imu->transition_factor[1] = 524.288f;
        break;
    case ICM42688_GFS_125DPS:
        imu->transition_factor[1] = 262.144f;
        break;
    case ICM42688_GFS_250DPS:
        imu->transition_factor[1] = 131.072f;
        break;
    case ICM42688_GFS_500DPS:
        imu->transition_factor[1] = 65.536f;
        break;
    case ICM42688_GFS_1000DPS:
        imu->transition_factor[1] = 32.768f;
        break;
    case ICM42688_GFS_2000DPS:
        imu->transition_factor[1] = 16.384f;
        break;
    default:
        zf_log(0, "ICM42688_GFS set error.");
        return_state = 1;
        break;
    }

    return return_state;
}

icm42688_obj_t imu_icm42688_init(spi_index_enum spi, spi_sck_pin_enum sck, spi_mosi_pin_enum mosi, spi_miso_pin_enum miso, gpio_pin_enum cs, enum icm42688_afs afs, enum icm42688_aodr aodr, enum icm42688_gfs gfs, enum icm42688_godr godr)
{
    icm42688_obj_t imu;
    memset(&imu, 0, sizeof(imu));

    imu.spi = spi;
    imu.sck = sck;
    imu.mosi = mosi;
    imu.miso = miso;
    imu.cs = cs;
    imu.status = 0;

    system_delay_ms(20);

    spi_init(imu.spi, ICM42688_SPI_MODE, ICM42688_SPI_SPEED, imu.sck, imu.mosi, imu.miso, SPI_CS_NULL);
    gpio_init(imu.cs, GPO, GPIO_HIGH, GPO_PUSH_PULL);

    if (icm42688_self_check(&imu))
    {
        zf_log(0, "icm42688 self check error.");
        return imu;
    }

    icm42688_write_register(&imu, ICM42688_PWR_MGMT0, 0x00);
    system_delay_ms(10);

    if (icm42688_set_range(&imu, afs, aodr, gfs, godr))
    {
        zf_log(0, "icm42688 set range error.");
        return imu;
    }

    icm42688_write_register(&imu, ICM42688_PWR_MGMT0, 0x0F);
    system_delay_ms(10);

    imu.status = 1;
    return imu;
}

void imu_icm42688_get_acc(icm42688_obj_t *imu)
{
    if (!imu || !imu->status)
    {
        return;
    }

    vuint8 dat[6];
    icm42688_read_registers(imu, ICM42688_ACCEL_DATA_X1, dat, 6);
    imu->acc_x = (vint16)(((vuint16)dat[0] << 8) | dat[1]);
    imu->acc_y = (vint16)(((vuint16)dat[2] << 8) | dat[3]);
    imu->acc_z = (vint16)(((vuint16)dat[4] << 8) | dat[5]);
}

void imu_icm42688_get_gyro(icm42688_obj_t *imu)
{
    if (!imu || !imu->status)
    {
        return;
    }

    vuint8 dat[6];
    icm42688_read_registers(imu, ICM42688_GYRO_DATA_X1, dat, 6);
    imu->gyro_x = (vint16)(((vuint16)dat[0] << 8) | dat[1]);
    imu->gyro_y = (vint16)(((vuint16)dat[2] << 8) | dat[3]);
    imu->gyro_z = (vint16)(((vuint16)dat[4] << 8) | dat[5]);
}

float imu_icm42688_acc_transition(const icm42688_obj_t *imu, vint16 acc_value)
{
    if (!imu)
    {
        return 0.0f;
    }
    return (float)(acc_value) / imu->transition_factor[0];
}

float imu_icm42688_gyro_transition(const icm42688_obj_t *imu, vint16 gyro_value)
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

static void icm42688_init_op(void *obj, spi_index_enum spi, spi_sck_pin_enum sck, spi_mosi_pin_enum mosi, spi_miso_pin_enum miso, gpio_pin_enum cs) {
    icm42688_obj_t *sensor = (icm42688_obj_t *)obj;
    *sensor = imu_icm42688_init(spi, sck, mosi, miso, cs, ICM42688_AFS_16G, ICM42688_AODR_1000HZ, ICM42688_GFS_2000DPS, ICM42688_GODR_1000HZ);
}
static void icm42688_get_data_op(void *obj, float *acc, float *gyro) {
    icm42688_obj_t *sensor = (icm42688_obj_t *)obj;
    imu_icm42688_get_acc(sensor);
    imu_icm42688_get_gyro(sensor);
    acc[0] = imu_icm42688_acc_transition(sensor, sensor->acc_x) * GRAVITY_MSS;
    acc[1] = imu_icm42688_acc_transition(sensor, sensor->acc_y) * GRAVITY_MSS;
    acc[2] = imu_icm42688_acc_transition(sensor, sensor->acc_z) * GRAVITY_MSS;
    gyro[0] = imu_icm42688_gyro_transition(sensor, sensor->gyro_x) * DEG_TO_RAD_F;
    gyro[1] = imu_icm42688_gyro_transition(sensor, sensor->gyro_y) * DEG_TO_RAD_F;
    gyro[2] = imu_icm42688_gyro_transition(sensor, sensor->gyro_z) * DEG_TO_RAD_F;
}
static vuint8 icm42688_get_status_op(void *obj) {
    return ((icm42688_obj_t *)obj)->status;
}
static const imu_ops_t ops_icm42688 = { icm42688_init_op, icm42688_get_data_op, icm42688_get_status_op };

const imu_ops_t* icm42688_get_ops(void) {
    return &ops_icm42688;
}
