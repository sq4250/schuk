#include "imu660rb.h"
#include "imu.h"
#include "system/log/system_log.h"
#include "zf_driver_delay.h"
#include "zf_driver_spi.h"
#include "zf_driver_gpio.h"
#include "phys_const.h"
#include <string.h>

static void imu660rb_cs_control(const imu660rb_obj_t *imu, vuint8 level)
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

static void imu660rb_write_register(const imu660rb_obj_t *imu, vuint8 reg, vuint8 data)
{
    imu660rb_cs_control(imu, 0);
    spi_write_8bit_register(imu->spi, reg | IMU660RB_SPI_W, data);
    imu660rb_cs_control(imu, 1);
}

static vuint8 imu660rb_read_register(const imu660rb_obj_t *imu, vuint8 reg)
{
    vuint8 data = 0;
    imu660rb_cs_control(imu, 0);
    data = spi_read_8bit_register(imu->spi, reg | IMU660RB_SPI_R);
    imu660rb_cs_control(imu, 1);
    return data;
}

static void imu660rb_read_registers(const imu660rb_obj_t *imu, vuint8 reg, vuint8 *data, vuint32 len)
{
    imu660rb_cs_control(imu, 0);
    spi_read_8bit_registers(imu->spi, reg | IMU660RB_SPI_R, (uint8 *)data, len);
    imu660rb_cs_control(imu, 1);
}

static vuint8 imu660rb_self_check(const imu660rb_obj_t *imu)
{
    vuint8 dat = 0;
    vuint16 timeout_count = 0;

    while (0x6B != dat)
    {
        if (IMU660RB_TIMEOUT_COUNT < timeout_count++)
        {
            return 1;
        }
        dat = imu660rb_read_register(imu, IMU660RB_WHO_AM_I);
        system_delay_ms(10);
    }
    return 0;
}

imu660rb_obj_t imu_imu660rb_init(spi_index_enum spi, spi_sck_pin_enum sck, spi_mosi_pin_enum mosi, spi_miso_pin_enum miso, gpio_pin_enum cs, imu660rb_acc_sample_config acc_range, imu660rb_gyro_sample_config gyro_range)
{
    imu660rb_obj_t imu;
    memset(&imu, 0, sizeof(imu));

    imu.spi = spi;
    imu.sck = sck;
    imu.mosi = mosi;
    imu.miso = miso;
    imu.cs = cs;
    imu.status = 0;

    system_delay_ms(10);

    spi_init(imu.spi, IMU660RB_SPI_MODE, IMU660RB_SPI_SPEED, imu.sck, imu.mosi, imu.miso, SPI_CS_NULL);
    gpio_init(imu.cs, GPO, GPIO_LOW, GPO_PUSH_PULL);

    imu660rb_write_register(&imu, IMU660RB_FUNC_CFG_ACCESS, 0x00);
    imu660rb_write_register(&imu, IMU660RB_CTRL3_C, 0x01);
    system_delay_ms(2);
    imu660rb_write_register(&imu, IMU660RB_FUNC_CFG_ACCESS, 0x00);

    if (imu660rb_self_check(&imu))
    {
        zf_log(0, "IMU660RB acc and gyro self check error.");
        return imu;
    }

    imu660rb_write_register(&imu, IMU660RB_INT1_CTRL, 0x03);

    switch (acc_range)
    {
    case IMU660RB_ACC_SAMPLE_SGN_2G:
        imu660rb_write_register(&imu, IMU660RB_CTRL1_XL, 0x30);
        imu.transition_factor[0] = 16393.0f;
        break;
    case IMU660RB_ACC_SAMPLE_SGN_4G:
        imu660rb_write_register(&imu, IMU660RB_CTRL1_XL, 0x38);
        imu.transition_factor[0] = 8197.0f;
        break;
    case IMU660RB_ACC_SAMPLE_SGN_8G:
        imu660rb_write_register(&imu, IMU660RB_CTRL1_XL, 0x3C);
        imu.transition_factor[0] = 4098.0f;
        break;
    case IMU660RB_ACC_SAMPLE_SGN_16G:
        imu660rb_write_register(&imu, IMU660RB_CTRL1_XL, 0x34);
        imu.transition_factor[0] = 2049.0f;
        break;
    default:
        zf_log(0, "IMU660RB_ACC_SAMPLE_DEFAULT set error.");
        return imu;
    }

    switch (gyro_range)
    {
    case IMU660RB_GYRO_SAMPLE_SGN_125DPS:
        imu660rb_write_register(&imu, IMU660RB_CTRL2_G, 0x52);
        imu.transition_factor[1] = 228.6f;
        break;
    case IMU660RB_GYRO_SAMPLE_SGN_250DPS:
        imu660rb_write_register(&imu, IMU660RB_CTRL2_G, 0x50);
        imu.transition_factor[1] = 114.3f;
        break;
    case IMU660RB_GYRO_SAMPLE_SGN_500DPS:
        imu660rb_write_register(&imu, IMU660RB_CTRL2_G, 0x54);
        imu.transition_factor[1] = 57.1f;
        break;
    case IMU660RB_GYRO_SAMPLE_SGN_1000DPS:
        imu660rb_write_register(&imu, IMU660RB_CTRL2_G, 0x58);
        imu.transition_factor[1] = 28.6f;
        break;
    case IMU660RB_GYRO_SAMPLE_SGN_2000DPS:
        imu660rb_write_register(&imu, IMU660RB_CTRL2_G, 0x5C);
        imu.transition_factor[1] = 14.3f;
        break;
    case IMU660RB_GYRO_SAMPLE_SGN_4000DPS:
        imu660rb_write_register(&imu, IMU660RB_CTRL2_G, 0x51);
        imu.transition_factor[1] = 7.1f;
        break;
    default:
        zf_log(0, "IMU660RB_GYRO_SAMPLE_DEFAULT set error.");
        return imu;
    }

    imu660rb_write_register(&imu, IMU660RB_CTRL3_C, 0x44);
    imu660rb_write_register(&imu, IMU660RB_CTRL4_C, 0x02);
    imu660rb_write_register(&imu, IMU660RB_CTRL5_C, 0x00);
    imu660rb_write_register(&imu, IMU660RB_CTRL6_C, 0x00);
    imu660rb_write_register(&imu, IMU660RB_CTRL7_G, 0x00);
    imu660rb_write_register(&imu, IMU660RB_CTRL9_XL, 0x01);

    imu.status = 1;
    return imu;
}

void imu_imu660rb_get_acc(imu660rb_obj_t *imu)
{
    if (!imu || !imu->status)
    {
        return;
    }

    vuint8 dat[6];
    imu660rb_read_registers(imu, IMU660RB_OUTX_L_A, dat, 6);
    imu->acc_x = (vint16)(((vuint16)dat[1] << 8) | dat[0]);
    imu->acc_y = (vint16)(((vuint16)dat[3] << 8) | dat[2]);
    imu->acc_z = (vint16)(((vuint16)dat[5] << 8) | dat[4]);
}

void imu_imu660rb_get_gyro(imu660rb_obj_t *imu)
{
    if (!imu || !imu->status)
    {
        return;
    }

    vuint8 dat[6];
    imu660rb_read_registers(imu, IMU660RB_OUTX_L_G, dat, 6);
    imu->gyro_x = (vint16)(((vuint16)dat[1] << 8) | dat[0]);
    imu->gyro_y = (vint16)(((vuint16)dat[3] << 8) | dat[2]);
    imu->gyro_z = (vint16)(((vuint16)dat[5] << 8) | dat[4]);
}

float imu_imu660rb_acc_transition(const imu660rb_obj_t *imu, vint16 acc_value)
{
    if (!imu)
    {
        return 0.0f;
    }
    return (float)(acc_value) / imu->transition_factor[0];
}

float imu_imu660rb_gyro_transition(const imu660rb_obj_t *imu, vint16 gyro_value)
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

static void imu660rb_init_op(void *obj, spi_index_enum spi, spi_sck_pin_enum sck, spi_mosi_pin_enum mosi, spi_miso_pin_enum miso, gpio_pin_enum cs) {
    imu660rb_obj_t *sensor = (imu660rb_obj_t *)obj;
    *sensor = imu_imu660rb_init(spi, sck, mosi, miso, cs, IMU660RB_ACC_SAMPLE_SGN_8G, IMU660RB_GYRO_SAMPLE_SGN_2000DPS);
}
static void imu660rb_get_data_op(void *obj, float *acc, float *gyro) {
    imu660rb_obj_t *sensor = (imu660rb_obj_t *)obj;
    imu_imu660rb_get_acc(sensor);
    imu_imu660rb_get_gyro(sensor);
    acc[0] = imu_imu660rb_acc_transition(sensor, sensor->acc_x) * GRAVITY_MSS;
    acc[1] = imu_imu660rb_acc_transition(sensor, sensor->acc_y) * GRAVITY_MSS;
    acc[2] = imu_imu660rb_acc_transition(sensor, sensor->acc_z) * GRAVITY_MSS;
    gyro[0] = imu_imu660rb_gyro_transition(sensor, sensor->gyro_x) * DEG_TO_RAD_F;
    gyro[1] = imu_imu660rb_gyro_transition(sensor, sensor->gyro_y) * DEG_TO_RAD_F;
    gyro[2] = imu_imu660rb_gyro_transition(sensor, sensor->gyro_z) * DEG_TO_RAD_F;
}
static vuint8 imu660rb_get_status_op(void *obj) {
    return ((imu660rb_obj_t *)obj)->status;
}
static const imu_ops_t ops_660rb = { imu660rb_init_op, imu660rb_get_data_op, imu660rb_get_status_op };

const imu_ops_t* imu660rb_get_ops(void) {
    return &ops_660rb;
}
