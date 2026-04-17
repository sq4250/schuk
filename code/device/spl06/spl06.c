#include "spl06.h"
#include "zf_driver_delay.h"

static int16_t spl06_read_register(spl06_obj_t *spl06_obj, uint8 reg_addr)
{
    return (int16_t)soft_iic_read_8bit_register(&spl06_obj->iic_obj, reg_addr);
}

static void spl06_write_register(spl06_obj_t *spl06_obj, uint8 reg_addr, uint8 data)
{
    soft_iic_write_8bit_register(&spl06_obj->iic_obj, reg_addr, data);
}

static spl06_obj_t *spl06_get_from_handle(device_handle_t *handle)
{
    if ((NULL == handle) || (NULL == handle->device) || (handle->type != DEVICE_SPL06))
    {
        return NULL;
    }

    return (spl06_obj_t *)handle->device;
}

static int32_t spl06_read_raw_pressure(spl06_obj_t *spl06_obj)
{
    uint8 b2 = soft_iic_read_8bit_register(&spl06_obj->iic_obj, SPL06_REG_PSR_B2);
    uint8 b1 = soft_iic_read_8bit_register(&spl06_obj->iic_obj, SPL06_REG_PSR_B1);
    uint8 b0 = soft_iic_read_8bit_register(&spl06_obj->iic_obj, SPL06_REG_PSR_B0);
    int32_t raw = ((int32_t)b2 << 16) | ((int32_t)b1 << 8) | ((int32_t)b0);

    raw = (raw << 8) >> 8;
    return raw;
}

static int32_t spl06_read_raw_temperature(spl06_obj_t *spl06_obj)
{
    uint8 b2 = soft_iic_read_8bit_register(&spl06_obj->iic_obj, SPL06_REG_TMP_B2);
    uint8 b1 = soft_iic_read_8bit_register(&spl06_obj->iic_obj, SPL06_REG_TMP_B1);
    uint8 b0 = soft_iic_read_8bit_register(&spl06_obj->iic_obj, SPL06_REG_TMP_B0);
    int32_t raw = ((int32_t)b2 << 16) | ((int32_t)b1 << 8) | ((int32_t)b0);

    raw = (raw << 8) >> 8;
    return raw;
}

static uint8 spl06_is_pressure_ready(spl06_obj_t *spl06_obj)
{
    return (spl06_read_register(spl06_obj, SPL06_REG_MEAS_CFG) & 0x10U) ? 1U : 0U;
}

static void spl06_read_calibration_coefficients(spl06_obj_t *spl06_obj)
{
    uint8 coef[18];

    soft_iic_read_8bit_registers(&spl06_obj->iic_obj, SPL06_REG_COEF_START, coef, 18);

    spl06_obj->c0 = (int16_t)((coef[0] << 4) | (coef[1] >> 4));
    if (spl06_obj->c0 & 0x0800)
    {
        spl06_obj->c0 |= 0xF000;
    }

    spl06_obj->c1 = (int16_t)(((coef[1] & 0x0F) << 8) | coef[2]);
    if (spl06_obj->c1 & 0x0800)
    {
        spl06_obj->c1 |= 0xF000;
    }

    spl06_obj->c00 = (int32_t)((coef[3] << 12) | (coef[4] << 4) | (coef[5] >> 4));
    if (spl06_obj->c00 & 0x00080000)
    {
        spl06_obj->c00 |= 0xFFF00000;
    }

    spl06_obj->c10 = (int32_t)(((coef[5] & 0x0F) << 16) | (coef[6] << 8) | coef[7]);
    if (spl06_obj->c10 & 0x00080000)
    {
        spl06_obj->c10 |= 0xFFF00000;
    }

    spl06_obj->c01 = (int16_t)((coef[8] << 8) | coef[9]);
    spl06_obj->c11 = (int16_t)((coef[10] << 8) | coef[11]);
    spl06_obj->c20 = (int16_t)((coef[12] << 8) | coef[13]);
    spl06_obj->c21 = (int16_t)((coef[14] << 8) | coef[15]);
    spl06_obj->c30 = (int16_t)((coef[16] << 8) | coef[17]);
}

static float spl06_compensate_pressure(spl06_obj_t *spl06_obj, int32_t raw_p, int32_t raw_t)
{
    float Traw_sc = (float)raw_t / SPL06_KT;
    float Praw_sc = (float)raw_p / SPL06_KP;

    return (float)spl06_obj->c00
           + Praw_sc * ((float)spl06_obj->c10 + Praw_sc * ((float)spl06_obj->c20 + Praw_sc * (float)spl06_obj->c30))
           + Traw_sc * (float)spl06_obj->c01
           + Traw_sc * Praw_sc * ((float)spl06_obj->c11 + Praw_sc * (float)spl06_obj->c21);
}

static float spl06_compensate_temperature(spl06_obj_t *spl06_obj, int32_t raw_t)
{
    float Traw_sc = (float)raw_t / SPL06_KT;

    return (float)spl06_obj->c0 * 0.5f + (float)spl06_obj->c1 * Traw_sc;
}

static void spl06_calibrate_initial_pressure(spl06_obj_t *spl06_obj)
{
    float pressure_sum = 0.0f;
    const uint8 avg_count = 20U;

    for (uint8 i = 0U; i < 5U; i++)
    {
        while (!spl06_is_pressure_ready(spl06_obj))
        {
        }

        for (volatile uint32 delay = 0xFFFF; delay > 0; delay--)
        {
        }
    }

    for (uint8 i = 0U; i < avg_count; i++)
    {
        int32_t raw_p = 0;
        int32_t raw_t = 0;

        while (!spl06_is_pressure_ready(spl06_obj))
        {
        }

        raw_p = spl06_read_raw_pressure(spl06_obj);
        raw_t = spl06_read_raw_temperature(spl06_obj);
        pressure_sum += spl06_compensate_pressure(spl06_obj, raw_p, raw_t);

        for (volatile uint32 delay = 0xFFFF; delay > 0; delay--)
        {
        }
    }

    spl06_obj->initial_pressure = pressure_sum / (float)avg_count;
    spl06_obj->pressure = spl06_obj->initial_pressure;
    spl06_obj->temperature = 0.0f;
    spl06_obj->relative_altitude = 0.0f;
    spl06_obj->updated = 0U;
    spl06_obj->data_valid = 1U;
}

spl06_obj_t spl06_init(uint32 scl_pin, uint32 sda_pin, uint32 delay)
{
    spl06_obj_t spl06_obj = {0};

    spl06_obj.initial_pressure = 0.0f;
    spl06_obj.initial_altitude = 0.0f;
    spl06_obj.pressure = 0.0f;
    spl06_obj.temperature = 0.0f;
    spl06_obj.relative_altitude = 0.0f;
    spl06_obj.updated = 0U;
    spl06_obj.data_valid = 0U;
    spl06_obj.is_initialized = 0U;

    soft_iic_init(&spl06_obj.iic_obj,
                  SPL06_IIC_ADDR,
                  (0U == delay) ? SPL06_DEFAULT_IIC_DELAY : delay,
                  (gpio_pin_enum)scl_pin,
                  (gpio_pin_enum)sda_pin);

    system_delay_ms(SPL06_POWER_ON_DELAY_MS);

    for (volatile uint32 delay = 0xFFFF; delay > 0; delay--)
    {
    }

    spl06_write_register(&spl06_obj, SPL06_REG_RESET, 0x09);

    for (volatile uint32 delay = 0xFFFFF; delay > 0; delay--)
    {
    }

    spl06_read_calibration_coefficients(&spl06_obj);

    spl06_write_register(&spl06_obj, SPL06_REG_PRS_CFG, SPL06_PRS_CFG_RATE_128HZ);
    spl06_write_register(&spl06_obj, SPL06_REG_TMP_CFG, SPL06_TMP_CFG_EXT);
    spl06_write_register(&spl06_obj, SPL06_REG_CFG_REG, SPL06_CFG_REG_SHIFT_DIS);
    spl06_write_register(&spl06_obj, SPL06_REG_MEAS_CFG, SPL06_MEAS_CTRL_CONTINUOUS);

    for (volatile uint32 delay = 0xFFFF; delay > 0; delay--)
    {
    }

    spl06_obj.is_initialized = 1U;
    spl06_calibrate_initial_pressure(&spl06_obj);
    return spl06_obj;
}

void spl06_update(device_handle_t *handle)
{
    spl06_obj_t *spl06_obj = spl06_get_from_handle(handle);
    int32_t raw_p = 0;
    int32_t raw_t = 0;
    float pressure = 0.0f;

    if ((NULL == spl06_obj) || (0U == spl06_obj->is_initialized))
    {
        return;
    }

    if (!spl06_is_pressure_ready(spl06_obj))
    {
        return;
    }

    raw_p = spl06_read_raw_pressure(spl06_obj);
    raw_t = spl06_read_raw_temperature(spl06_obj);
    pressure = spl06_compensate_pressure(spl06_obj, raw_p, raw_t);

    spl06_obj->pressure = pressure;
    spl06_obj->temperature = spl06_compensate_temperature(spl06_obj, raw_t);
    spl06_obj->relative_altitude = 8.43f * (spl06_obj->initial_pressure - pressure);
    spl06_obj->updated = 1U;
    spl06_obj->data_valid = 1U;
}

spl06_data_t spl06_read(device_handle_t *handle, uint8 *updated)
{
    spl06_data_t data = {0};
    spl06_obj_t *spl06_obj = spl06_get_from_handle(handle);

    if (NULL == spl06_obj)
    {
        if (NULL != updated)
        {
            *updated = 0U;
        }

        return data;
    }

    data.pressure = spl06_obj->pressure;
    data.temperature = spl06_obj->temperature;
    data.relative_altitude = spl06_obj->relative_altitude;
    data.valid = spl06_obj->data_valid;
    data.updated = spl06_obj->updated;

    if (NULL != updated)
    {
        *updated = spl06_obj->updated;
    }

    spl06_obj->updated = 0U;
    return data;
}
