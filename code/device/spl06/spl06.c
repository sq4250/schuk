#include "spl06.h"

#include "zf_driver_delay.h"

#include <string.h>

static const float spl06_scale_factors[8] = {
    524288.0f,
    1572864.0f,
    3670016.0f,
    7864320.0f,
    253952.0f,
    516096.0f,
    1040384.0f,
    2088960.0f,
};

static spl06_obj_t *spl06_get_from_handle(device_handle_t *handle)
{
    if ((NULL == handle) || (NULL == handle->device) || (handle->type != DEVICE_SPL06))
    {
        return NULL;
    }

    return (spl06_obj_t *)handle->device;
}

static void spl06_write_register(spl06_obj_t *sensor, uint8 reg, uint8 data)
{
    soft_iic_write_8bit_register(&sensor->soft_iic_obj, reg, data);
}

static uint8 spl06_read_register(spl06_obj_t *sensor, uint8 reg)
{
    return soft_iic_read_8bit_register(&sensor->soft_iic_obj, reg);
}

static void spl06_read_registers(spl06_obj_t *sensor, uint8 reg, uint8 *data, uint32 len)
{
    soft_iic_read_8bit_registers(&sensor->soft_iic_obj, reg, data, len);
}

static int32 spl06_sign_extend(uint32 value, uint8 bits)
{
    uint32 sign_bit = 1UL << (bits - 1U);
    uint32 mask = (sign_bit << 1U) - 1UL;

    value &= mask;
    if (0U != (value & sign_bit))
    {
        value |= ~mask;
    }

    return (int32)value;
}

static uint8 spl06_wait_ready(spl06_obj_t *sensor, uint8 require_coeff)
{
    uint32 i = 0U;

    if (NULL == sensor)
    {
        return 0U;
    }

    for (i = 0U; i < SPL06_READY_TIMEOUT_MS; ++i)
    {
        uint8 meas_cfg = spl06_read_register(sensor, SPL06_REG_MEAS_CFG);
        uint8 sensor_ready = (uint8)((meas_cfg & SPL06_MEAS_CFG_SENSOR_RDY) != 0U);
        uint8 coef_ready = (uint8)((meas_cfg & SPL06_MEAS_CFG_COEF_RDY) != 0U);

        if (sensor_ready && (!require_coeff || coef_ready))
        {
            return 1U;
        }

        system_delay_ms(SPL06_INIT_RETRY_DELAY_MS);
    }

    return 0U;
}

static uint8 spl06_validate_config(const spl06_config_t *config)
{
    if (NULL == config)
    {
        return 0U;
    }

    if ((config->pressure_rate > SPL06_RATE_128HZ) ||
        (config->pressure_oversampling > SPL06_OVERSAMPLING_128X) ||
        (config->temperature_rate > SPL06_RATE_128HZ) ||
        (config->temperature_oversampling > SPL06_OVERSAMPLING_128X))
    {
        return 0U;
    }

    return 1U;
}

static uint8 spl06_read_coefficients(spl06_obj_t *sensor)
{
    uint8 coef[18] = {0};

    if (NULL == sensor)
    {
        return 0U;
    }

    spl06_read_registers(sensor, SPL06_REG_COEF, coef, sizeof(coef));

    sensor->c0 = (int16)spl06_sign_extend((((uint32)coef[0] << 4U) | ((uint32)coef[1] >> 4U)), 12U);
    sensor->c1 = (int16)spl06_sign_extend(((((uint32)coef[1] & 0x0FU) << 8U) | (uint32)coef[2]), 12U);

    sensor->c00 = spl06_sign_extend((((uint32)coef[3] << 12U) |
                                     ((uint32)coef[4] << 4U) |
                                     ((uint32)coef[5] >> 4U)), 20U);

    sensor->c10 = spl06_sign_extend(((((uint32)coef[5] & 0x0FU) << 16U) |
                                     ((uint32)coef[6] << 8U) |
                                     (uint32)coef[7]), 20U);

    sensor->c01 = (int16)spl06_sign_extend((((uint32)coef[8] << 8U) | (uint32)coef[9]), 16U);
    sensor->c11 = (int16)spl06_sign_extend((((uint32)coef[10] << 8U) | (uint32)coef[11]), 16U);
    sensor->c20 = (int16)spl06_sign_extend((((uint32)coef[12] << 8U) | (uint32)coef[13]), 16U);
    sensor->c21 = (int16)spl06_sign_extend((((uint32)coef[14] << 8U) | (uint32)coef[15]), 16U);
    sensor->c30 = (int16)spl06_sign_extend((((uint32)coef[16] << 8U) | (uint32)coef[17]), 16U);

    return 1U;
}

static int32 spl06_read_raw24(spl06_obj_t *sensor, uint8 start_reg)
{
    uint8 data[3] = {0};

    spl06_read_registers(sensor, start_reg, data, sizeof(data));
    return spl06_sign_extend((((uint32)data[0] << 16U) |
                              ((uint32)data[1] << 8U) |
                              (uint32)data[2]), 24U);
}

static float spl06_compensate_temperature(const spl06_obj_t *sensor, int32 raw_temperature)
{
    float raw_scaled = (float)raw_temperature / spl06_scale_factors[sensor->config.temperature_oversampling];

    return ((float)sensor->c0 * 0.5f) + ((float)sensor->c1 * raw_scaled);
}

static float spl06_compensate_pressure(const spl06_obj_t *sensor, int32 raw_pressure, int32 raw_temperature)
{
    float p_sc = (float)raw_pressure / spl06_scale_factors[sensor->config.pressure_oversampling];
    float t_sc = (float)raw_temperature / spl06_scale_factors[sensor->config.temperature_oversampling];

    return (float)sensor->c00
         + p_sc * ((float)sensor->c10
         + p_sc * ((float)sensor->c20
         + p_sc * (float)sensor->c30))
         + t_sc * (float)sensor->c01
         + t_sc * p_sc * ((float)sensor->c11 + p_sc * (float)sensor->c21);
}

spl06_config_t spl06_get_default_config(void)
{
    spl06_config_t config;

    config.pressure_rate = SPL06_RATE_4HZ;
    config.pressure_oversampling = SPL06_OVERSAMPLING_64X;
    config.temperature_rate = SPL06_RATE_4HZ;
    config.temperature_oversampling = SPL06_OVERSAMPLING_SINGLE;

    return config;
}

static uint8 spl06_configure_sensor(spl06_obj_t *sensor, const spl06_config_t *config)
{
    spl06_config_t applied_config;
    uint8 prs_cfg;
    uint8 tmp_cfg;
    uint8 cfg_reg = 0U;

    if (NULL == sensor)
    {
        return 0U;
    }

    applied_config = (NULL == config) ? spl06_get_default_config() : *config;
    if (!spl06_validate_config(&applied_config))
    {
        sensor->status = SPL06_STATUS_HW_ERROR;
        return 0U;
    }

    prs_cfg = (uint8)(((applied_config.pressure_rate & 0x07U) << 4U) |
                      (applied_config.pressure_oversampling & 0x0FU));
    tmp_cfg = (uint8)(SPL06_TMP_CFG_EXT_SENSOR |
                      ((applied_config.temperature_rate & 0x07U) << 4U) |
                      (applied_config.temperature_oversampling & 0x07U));

    if (applied_config.temperature_oversampling >= SPL06_OVERSAMPLING_16X)
    {
        cfg_reg |= SPL06_CFG_T_SHIFT;
    }

    if (applied_config.pressure_oversampling >= SPL06_OVERSAMPLING_16X)
    {
        cfg_reg |= SPL06_CFG_P_SHIFT;
    }

    spl06_write_register(sensor, SPL06_REG_MEAS_CFG, SPL06_MEAS_CTRL_IDLE);
    spl06_write_register(sensor, SPL06_REG_CFG_REG, cfg_reg);
    spl06_write_register(sensor, SPL06_REG_PRS_CFG, prs_cfg);
    spl06_write_register(sensor, SPL06_REG_TMP_CFG, tmp_cfg);

    if ((spl06_read_register(sensor, SPL06_REG_CFG_REG) != cfg_reg) ||
        (spl06_read_register(sensor, SPL06_REG_PRS_CFG) != prs_cfg) ||
        (spl06_read_register(sensor, SPL06_REG_TMP_CFG) != tmp_cfg))
    {
        sensor->status = SPL06_STATUS_HW_ERROR;
        return 0U;
    }

    spl06_write_register(sensor, SPL06_REG_MEAS_CFG, SPL06_MEAS_CTRL_CONTINUOUS);
    if ((spl06_read_register(sensor, SPL06_REG_MEAS_CFG) & 0x07U) != SPL06_MEAS_CTRL_CONTINUOUS)
    {
        sensor->status = SPL06_STATUS_HW_ERROR;
        return 0U;
    }

    sensor->config = applied_config;
    sensor->updated = 0U;
    sensor->temperature_valid = 0U;
    sensor->status = SPL06_STATUS_NOT_READY;

    return 1U;
}

uint8 spl06_configure(device_handle_t *handle, const spl06_config_t *config)
{
    spl06_obj_t *sensor = spl06_get_from_handle(handle);

    if (NULL == sensor)
    {
        return 0U;
    }

    return spl06_configure_sensor(sensor, config);
}

spl06_obj_t spl06_init(uint32 scl_pin, uint32 sda_pin, uint8 i2c_addr, const spl06_config_t *config)
{
    spl06_obj_t sensor;
    uint8 id = 0U;

    memset(&sensor, 0, sizeof(sensor));
    soft_iic_init(&sensor.soft_iic_obj,
                  i2c_addr,
                  SPL06_DEFAULT_IIC_DELAY,
                  (gpio_pin_enum)scl_pin,
                  (gpio_pin_enum)sda_pin);

    sensor.status = SPL06_STATUS_HW_ERROR;

    spl06_write_register(&sensor, SPL06_REG_RESET, SPL06_RESET_SOFT_RST);
    if (!spl06_wait_ready(&sensor, 1U))
    {
        return sensor;
    }

    id = spl06_read_register(&sensor, SPL06_REG_ID);
    if ((id & SPL06_ID_PRODUCT_MASK) != SPL06_ID_PRODUCT_VALUE)
    {
        return sensor;
    }

    if (!spl06_read_coefficients(&sensor))
    {
        return sensor;
    }

    if (!spl06_configure_sensor(&sensor, config))
    {
        return sensor;
    }

    return sensor;
}

static uint8 spl06_update_sensor(spl06_obj_t *sensor)
{
    uint8 meas_cfg = 0U;
    uint8 prs_ready = 0U;
    uint8 tmp_ready = 0U;

    if (NULL == sensor)
    {
        return SPL06_STATUS_HW_ERROR;
    }

    sensor->updated = 0U;

    meas_cfg = spl06_read_register(sensor, SPL06_REG_MEAS_CFG);
    if (0U == (meas_cfg & SPL06_MEAS_CFG_SENSOR_RDY))
    {
        sensor->status = SPL06_STATUS_NOT_READY;
        return sensor->status;
    }

    prs_ready = (uint8)((meas_cfg & SPL06_MEAS_CFG_PRS_RDY) != 0U);
    tmp_ready = (uint8)((meas_cfg & SPL06_MEAS_CFG_TMP_RDY) != 0U);

    if (tmp_ready)
    {
        sensor->raw_temperature = spl06_read_raw24(sensor, SPL06_REG_TMP_B2);
        sensor->temperature_c = spl06_compensate_temperature(sensor, sensor->raw_temperature);
        sensor->temperature_valid = 1U;
    }

    if (prs_ready && sensor->temperature_valid)
    {
        sensor->raw_pressure = spl06_read_raw24(sensor, SPL06_REG_PRS_B2);
        sensor->pressure_pa = spl06_compensate_pressure(sensor,
                                                        sensor->raw_pressure,
                                                        sensor->raw_temperature);
        sensor->status = SPL06_STATUS_VALID;
        sensor->updated = 1U;
        sensor->update_seq++;
        return sensor->status;
    }

    if (tmp_ready)
    {
        sensor->status = SPL06_STATUS_NOT_READY;
        return sensor->status;
    }

    return sensor->status;
}

uint8 spl06_update(device_handle_t *handle)
{
    spl06_obj_t *sensor = spl06_get_from_handle(handle);

    if (NULL == sensor)
    {
        return SPL06_STATUS_HW_ERROR;
    }

    return spl06_update_sensor(sensor);
}

spl06_data_t spl06_read(device_handle_t *handle, uint8 *updated)
{
    spl06_data_t data;
    spl06_obj_t *sensor = spl06_get_from_handle(handle);

    memset(&data, 0, sizeof(data));

    if (NULL == sensor)
    {
        if (NULL != updated)
        {
            *updated = 0U;
        }
        data.status = SPL06_STATUS_HW_ERROR;
        return data;
    }

    if (NULL != updated)
    {
        *updated = sensor->updated;
    }

    data.pressure_pa = sensor->pressure_pa;
    data.pressure_hpa = sensor->pressure_pa * 0.01f;
    data.temperature_c = sensor->temperature_c;
    data.raw_pressure = sensor->raw_pressure;
    data.raw_temperature = sensor->raw_temperature;
    data.status = sensor->status;
    data.updated = sensor->updated;
    data.update_seq = sensor->update_seq;

    sensor->updated = 0U;

    return data;
}
