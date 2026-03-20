#include "imu660rc.h"
#include "imu.h"
#include "system/log/system_log.h"
#include "zf_driver_delay.h"
#include "zf_driver_spi.h"
#include "zf_driver_gpio.h"
#include "utils.h"
#include "phys_const.h"
#include <string.h>
#include <math.h>

static const imu660rc_config_t k_imu660rc_factory_default_config = {
    .acc_range = IMU660RC_ACC_SAMPLE_SGN_8G,
    .gyro_range = IMU660RC_GYRO_SAMPLE_SGN_2000DPS,
    .quaternion_rate = IMU660RC_QUATERNION_480HZ,
    .gyro_lpf1_enable = 1,
    .acc_lpf2_enable = 1,
    .ctrl4_value = 0x08,
    .emb_func_cfg_value = 0x30,
};

static imu660rc_config_t g_imu660rc_default_config = {
    .acc_range = IMU660RC_ACC_SAMPLE_SGN_8G,
    .gyro_range = IMU660RC_GYRO_SAMPLE_SGN_2000DPS,
    .quaternion_rate = IMU660RC_QUATERNION_480HZ,
    .gyro_lpf1_enable = 1,
    .acc_lpf2_enable = 1,
    .ctrl4_value = 0x08,
    .emb_func_cfg_value = 0x30,
};

// ============================================================================
// SPI 底层通信
// ============================================================================
static void imu660rc_cs_control(const imu660rc_obj_t *imu, vuint8 level)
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

static void imu660rc_write_register(const imu660rc_obj_t *imu, vuint8 reg, vuint8 data)
{
    imu660rc_cs_control(imu, 0);
    spi_write_8bit_register(imu->spi, reg | IMU660RC_SPI_W, data);
    imu660rc_cs_control(imu, 1);
}

static vuint8 imu660rc_read_register(const imu660rc_obj_t *imu, vuint8 reg)
{
    vuint8 data = 0;
    imu660rc_cs_control(imu, 0);
    data = spi_read_8bit_register(imu->spi, reg | IMU660RC_SPI_R);
    imu660rc_cs_control(imu, 1);
    return data;
}

static void imu660rc_read_registers(const imu660rc_obj_t *imu, vuint8 reg, vuint8 *data, vuint32 len)
{
    imu660rc_cs_control(imu, 0);
    spi_read_8bit_registers(imu->spi, reg | IMU660RC_SPI_R, (uint8 *)data, len);
    imu660rc_cs_control(imu, 1);
}

// ============================================================================
// 设备自检
// ============================================================================
static vuint8 imu660rc_self_check(const imu660rc_obj_t *imu)
{
    vuint8 dat = 0;
    vuint16 timeout_count = 0;

    while (0x70 != dat)
    {
        if (IMU660RC_TIMEOUT_COUNT < timeout_count++)
        {
            return 1;
        }
        dat = imu660rc_read_register(imu, IMU660RC_WHO_AM_I);
        system_delay_ms(10);
    }
    return 0;
}

void imu660rc_get_default_config(imu660rc_config_t *config)
{
    if (!config)
    {
        return;
    }

    *config = g_imu660rc_default_config;
}

void imu660rc_set_default_config(const imu660rc_config_t *config)
{
    if (!config)
    {
        g_imu660rc_default_config = k_imu660rc_factory_default_config;
        return;
    }

    g_imu660rc_default_config = *config;
}

static void imu660rc_resolve_config(const imu660rc_config_t *config, imu660rc_config_t *effective_config)
{
    if (!effective_config)
    {
        return;
    }

    if (config)
    {
        *effective_config = *config;
    }
    else
    {
        imu660rc_get_default_config(effective_config);
    }
}

static vuint8 imu660rc_apply_acc_range_config(imu660rc_obj_t *imu, imu660rc_acc_sample_config acc_range)
{
    switch (acc_range)
    {
    case IMU660RC_ACC_SAMPLE_SGN_2G:
        imu660rc_write_register(imu, IMU660RC_CTRL8, 0x00);
        imu->transition_factor[0] = 16393.4f;
        break;
    case IMU660RC_ACC_SAMPLE_SGN_4G:
        imu660rc_write_register(imu, IMU660RC_CTRL8, 0x01);
        imu->transition_factor[0] = 8196.7f;
        break;
    case IMU660RC_ACC_SAMPLE_SGN_8G:
        imu660rc_write_register(imu, IMU660RC_CTRL8, 0x02);
        imu->transition_factor[0] = 4098.4f;
        break;
    case IMU660RC_ACC_SAMPLE_SGN_16G:
        imu660rc_write_register(imu, IMU660RC_CTRL8, 0x03);
        imu->transition_factor[0] = 2049.2f;
        break;
    default:
        zf_log(0, "IMU660RC_ACC_SAMPLE set error.");
        return 1;
    }

    return 0;
}

static vuint8 imu660rc_apply_gyro_range_config(imu660rc_obj_t *imu, imu660rc_gyro_sample_config gyro_range)
{
    switch (gyro_range)
    {
    case IMU660RC_GYRO_SAMPLE_SGN_125DPS:
        imu660rc_write_register(imu, IMU660RC_CTRL6, 0x00);
        imu->transition_factor[1] = 228.6f;
        break;
    case IMU660RC_GYRO_SAMPLE_SGN_250DPS:
        imu660rc_write_register(imu, IMU660RC_CTRL6, 0x01);
        imu->transition_factor[1] = 114.3f;
        break;
    case IMU660RC_GYRO_SAMPLE_SGN_500DPS:
        imu660rc_write_register(imu, IMU660RC_CTRL6, 0x02);
        imu->transition_factor[1] = 57.1f;
        break;
    case IMU660RC_GYRO_SAMPLE_SGN_1000DPS:
        imu660rc_write_register(imu, IMU660RC_CTRL6, 0x03);
        imu->transition_factor[1] = 28.6f;
        break;
    case IMU660RC_GYRO_SAMPLE_SGN_2000DPS:
        imu660rc_write_register(imu, IMU660RC_CTRL6, 0x04);
        imu->transition_factor[1] = 14.3f;
        break;
    case IMU660RC_GYRO_SAMPLE_SGN_4000DPS:
        imu660rc_write_register(imu, IMU660RC_CTRL6, 0x0C);
        imu->transition_factor[1] = 7.1f;
        break;
    default:
        zf_log(0, "IMU660RC_GYRO_SAMPLE set error.");
        return 1;
    }

    return 0;
}

static vuint8 imu660rc_apply_range_config(imu660rc_obj_t *imu, const imu660rc_config_t *config)
{
    if (imu660rc_apply_acc_range_config(imu, config->acc_range))
    {
        return 1;
    }

    return imu660rc_apply_gyro_range_config(imu, config->gyro_range);
}

static void imu660rc_set_embedded_access(const imu660rc_obj_t *imu, vuint8 enable)
{
    imu660rc_write_register(imu, IMU660RC_FUNC_CFG_ACCESS, enable ? 0x80 : 0x00);
}

static void imu660rc_apply_base_odr_config(imu660rc_obj_t *imu)
{
    imu660rc_write_register(imu, IMU660RC_CTRL1, 0x07);
    imu660rc_write_register(imu, IMU660RC_CTRL2, 0x07);
}

static void imu660rc_apply_filter_config(imu660rc_obj_t *imu, const imu660rc_config_t *config)
{
    imu660rc_write_register(imu, IMU660RC_CTRL7, config->gyro_lpf1_enable ? 0x01 : 0x00);
    imu660rc_write_register(imu, IMU660RC_CTRL9, config->acc_lpf2_enable ? 0x08 : 0x00);
}

static void imu660rc_disable_quaternion_output(imu660rc_obj_t *imu)
{
    imu660rc_apply_base_odr_config(imu);
    imu660rc_write_register(imu, IMU660RC_CTRL4, 0x00);
    imu660rc_write_register(imu, IMU660RC_EMB_FUNC_CFG, 0x00);
    imu660rc_write_register(imu, IMU660RC_FIFO_CTRL3, 0x00);
    imu660rc_write_register(imu, IMU660RC_FIFO_CTRL4, 0x00);

    imu660rc_set_embedded_access(imu, 1);
    imu660rc_write_register(imu, IMU660RC_SFLP_ODR, 0x00);
    imu660rc_write_register(imu, IMU660RC_EMB_FUNC_EN_A, 0x00);
    imu660rc_write_register(imu, IMU660RC_EMB_FUNC_FIFO_EN_A, 0x00);
    imu660rc_write_register(imu, IMU660RC_EMB_FUNC_INIT_A, 0x00);
    imu660rc_set_embedded_access(imu, 0);
}

static void imu660rc_enable_quaternion_output(imu660rc_obj_t *imu, const imu660rc_config_t *config)
{
    vuint8 odr_value = (vuint8)(0x10 | (config->quaternion_rate + 3));
    vuint8 sflp_odr = (vuint8)(0x43 | (config->quaternion_rate << 3));

    imu660rc_write_register(imu, IMU660RC_CTRL4, config->ctrl4_value);
    imu660rc_write_register(imu, IMU660RC_EMB_FUNC_CFG, config->emb_func_cfg_value);
    imu660rc_write_register(imu, IMU660RC_CTRL1, odr_value);
    imu660rc_write_register(imu, IMU660RC_CTRL2, odr_value);
    imu660rc_write_register(imu, IMU660RC_FIFO_CTRL3, 0x77);
    imu660rc_write_register(imu, IMU660RC_FIFO_CTRL4, 0x06);

    imu660rc_set_embedded_access(imu, 1);
    imu660rc_write_register(imu, IMU660RC_SFLP_ODR, sflp_odr);
    imu660rc_write_register(imu, IMU660RC_EMB_FUNC_EN_A, 0x04);
    imu660rc_write_register(imu, IMU660RC_EMB_FUNC_FIFO_EN_A, 0x01);
    imu660rc_write_register(imu, IMU660RC_EMB_FUNC_INIT_A, 0x02);
    imu660rc_set_embedded_access(imu, 0);
}

static void imu660rc_apply_quaternion_config(imu660rc_obj_t *imu, const imu660rc_config_t *config)
{
    if (IMU660RC_QUATERNION_DISABLE == config->quaternion_rate)
    {
        imu660rc_disable_quaternion_output(imu);
        return;
    }

    imu660rc_enable_quaternion_output(imu, config);
}

// ============================================================================
// 初始化
// ============================================================================
imu660rc_obj_t imu_imu660rc_init(spi_index_enum spi, spi_sck_pin_enum sck, spi_mosi_pin_enum mosi, spi_miso_pin_enum miso, gpio_pin_enum cs, imu660rc_acc_sample_config acc_range, imu660rc_gyro_sample_config gyro_range)
{
    imu660rc_config_t config;

    imu660rc_get_default_config(&config);
    config.acc_range = acc_range;
    config.gyro_range = gyro_range;

    return imu_imu660rc_init_with_config(spi, sck, mosi, miso, cs, &config);
}

imu660rc_obj_t imu_imu660rc_init_with_config(spi_index_enum spi, spi_sck_pin_enum sck, spi_mosi_pin_enum mosi, spi_miso_pin_enum miso, gpio_pin_enum cs, const imu660rc_config_t *config)
{
    imu660rc_obj_t imu;
    imu660rc_config_t effective_config;
    memset(&imu, 0, sizeof(imu));

    imu.spi = spi;
    imu.sck = sck;
    imu.mosi = mosi;
    imu.miso = miso;
    imu.cs = cs;
    imu.status = 0;

    system_delay_ms(10);

    // 初始化 SPI 和 CS 引脚
    spi_init(imu.spi, IMU660RC_SPI_MODE, IMU660RC_SPI_SPEED, imu.sck, imu.mosi, imu.miso, SPI_CS_NULL);
    gpio_init(imu.cs, GPO, GPIO_LOW, GPO_PUSH_PULL);

    // 软件复位
    imu660rc_write_register(&imu, IMU660RC_FUNC_CFG_ACCESS, 0x00);
    imu660rc_write_register(&imu, IMU660RC_CTRL3, 0x01);  // SW_RESET
    system_delay_ms(50);
    imu660rc_write_register(&imu, IMU660RC_FUNC_CFG_ACCESS, 0x00);

    // WHO_AM_I 自检 (期望 0x70)
    if (imu660rc_self_check(&imu))
    {
        zf_log(0, "IMU660RC (LSM6DSV16X) self check error.");
        return imu;
    }

    imu660rc_resolve_config(config, &effective_config);

    imu.config = effective_config;

    // 启用 BDU (Block Data Update) + IF_INC (自动地址递增)
    imu660rc_write_register(&imu, IMU660RC_CTRL3, 0x44);

    // 设置数据就绪中断（加速度+陀螺仪）
    imu660rc_write_register(&imu, IMU660RC_INT1_CTRL, 0x03);

    if (imu660rc_apply_range_config(&imu, &imu.config))
    {
        return imu;
    }

    imu660rc_apply_filter_config(&imu, &imu.config);
    imu660rc_apply_quaternion_config(&imu, &imu.config);

    system_delay_ms(10);

    // 初始化四元数为单位四元数
    imu.quaternion.w = 1.0f;
    imu.quaternion.x = 0.0f;
    imu.quaternion.y = 0.0f;
    imu.quaternion.z = 0.0f;

    imu.status = 1;
    return imu;
}

// ============================================================================
// 加速度计数据读取
// ============================================================================
void imu_imu660rc_get_acc(imu660rc_obj_t *imu)
{
    if (!imu || !imu->status)
    {
        return;
    }

    vuint8 dat[6];
    imu660rc_read_registers(imu, IMU660RC_OUTX_L_A, dat, 6);
    imu->acc_x = (vint16)(((vuint16)dat[1] << 8) | dat[0]);
    imu->acc_y = (vint16)(((vuint16)dat[3] << 8) | dat[2]);
    imu->acc_z = (vint16)(((vuint16)dat[5] << 8) | dat[4]);
}

// ============================================================================
// 陀螺仪数据读取
// ============================================================================
void imu_imu660rc_get_gyro(imu660rc_obj_t *imu)
{
    if (!imu || !imu->status)
    {
        return;
    }

    vuint8 dat[6];
    imu660rc_read_registers(imu, IMU660RC_OUTX_L_G, dat, 6);
    imu->gyro_x = (vint16)(((vuint16)dat[1] << 8) | dat[0]);
    imu->gyro_y = (vint16)(((vuint16)dat[3] << 8) | dat[2]);
    imu->gyro_z = (vint16)(((vuint16)dat[5] << 8) | dat[4]);
}

// ============================================================================
// SFLP 四元数读取 (从 FIFO 中获取最新的游戏旋转向量)
// ============================================================================
void imu_imu660rc_get_quaternion(imu660rc_obj_t *imu)
{
    if (!imu || !imu->status || IMU660RC_QUATERNION_DISABLE == imu->config.quaternion_rate)
    {
        return;
    }

    // 读取 FIFO 中待读取的数据量
    vuint8 fifo_status[2];
    imu660rc_read_registers(imu, IMU660RC_FIFO_STATUS1, fifo_status, 2);
    vuint16 fifo_level = ((vuint16)(fifo_status[1] & 0x01) << 8) | fifo_status[0];

    if (fifo_level == 0)
    {
        return;
    }

    // 遍历 FIFO 中所有数据，提取最新的四元数
    vuint8 found = 0;
    float qx = 0.0f, qy = 0.0f, qz = 0.0f;

    for (vuint16 i = 0; i < fifo_level; i++)
    {
        // 读取 TAG + 6字节数据 = 7字节
        vuint8 fifo_data[7];
        imu660rc_read_registers(imu, IMU660RC_FIFO_DATA_OUT_TAG, fifo_data, 7);

        // TAG_SENSOR 在 bit[4:0]，右移3位得到 tag 的高5位
        vuint8 tag = fifo_data[0] >> 3;

        if (tag == IMU660RC_FIFO_TAG_GAME_RV)
        {
            // 四元数 x, y, z 存储为 half-precision float16
            vuint16 hx = ((vuint16)fifo_data[2] << 8) | fifo_data[1];
            vuint16 hy = ((vuint16)fifo_data[4] << 8) | fifo_data[3];
            vuint16 hz = ((vuint16)fifo_data[6] << 8) | fifo_data[5];

            qx = utils_fp16_to_float(hx);
            qy = utils_fp16_to_float(hy);
            qz = utils_fp16_to_float(hz);
            found = 1;
        }
    }

    if (found)
    {
        imu->quaternion.x = qx;
        imu->quaternion.y = qy;
        imu->quaternion.z = qz;

        // w = sqrt(1 - x² - y² - z²)，单位四元数约束
        float sq_sum = qx * qx + qy * qy + qz * qz;
        if (sq_sum <= 1.0f)
        {
            imu->quaternion.w = sqrtf(1.0f - sq_sum);
        }
        else
        {
            // 数值误差保护
            imu->quaternion.w = 0.0f;
        }
    }
}

// ============================================================================
// 物理单位转换
// ============================================================================
float imu_imu660rc_acc_transition(const imu660rc_obj_t *imu, vint16 acc_value)
{
    if (!imu)
    {
        return 0.0f;
    }
    return (float)(acc_value) / imu->transition_factor[0];
}

float imu_imu660rc_gyro_transition(const imu660rc_obj_t *imu, vint16 gyro_value)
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
static void imu660rc_init_op(void *obj, spi_index_enum spi, spi_sck_pin_enum sck, spi_mosi_pin_enum mosi, spi_miso_pin_enum miso, gpio_pin_enum cs) {
    imu660rc_obj_t *sensor = (imu660rc_obj_t *)obj;
    imu660rc_config_t config;

    imu660rc_get_default_config(&config);
    *sensor = imu_imu660rc_init_with_config(spi, sck, mosi, miso, cs, &config);
}

static void imu660rc_get_data_op(void *obj, float *acc, float *gyro) {
    imu660rc_obj_t *sensor = (imu660rc_obj_t *)obj;
    imu_imu660rc_get_acc(sensor);
    imu_imu660rc_get_gyro(sensor);
    acc[0] = imu_imu660rc_acc_transition(sensor, sensor->acc_x) * GRAVITY_MSS;
    acc[1] = imu_imu660rc_acc_transition(sensor, sensor->acc_y) * GRAVITY_MSS;
    acc[2] = imu_imu660rc_acc_transition(sensor, sensor->acc_z) * GRAVITY_MSS;
    gyro[0] = imu_imu660rc_gyro_transition(sensor, sensor->gyro_x) * DEG_TO_RAD_F;
    gyro[1] = imu_imu660rc_gyro_transition(sensor, sensor->gyro_y) * DEG_TO_RAD_F;
    gyro[2] = imu_imu660rc_gyro_transition(sensor, sensor->gyro_z) * DEG_TO_RAD_F;
}

static vuint8 imu660rc_get_status_op(void *obj) {
    return ((imu660rc_obj_t *)obj)->status;
}

static const imu_ops_t ops_660rc = { imu660rc_init_op, imu660rc_get_data_op, imu660rc_get_status_op };

const imu_ops_t* imu660rc_get_ops(void) {
    return &ops_660rc;
}
