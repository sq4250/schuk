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
    uint8 buf[3];

    soft_iic_read_8bit_registers(&spl06_obj->iic_obj, SPL06_REG_PSR_B2, buf, 3);
    int32_t raw = ((int32_t)buf[0] << 16) | ((int32_t)buf[1] << 8) | ((int32_t)buf[2]);

    return (raw << 8) >> 8;
}

static int32_t spl06_read_raw_temperature(spl06_obj_t *spl06_obj)
{
    uint8 buf[3];

    soft_iic_read_8bit_registers(&spl06_obj->iic_obj, SPL06_REG_TMP_B2, buf, 3);
    int32_t raw = ((int32_t)buf[0] << 16) | ((int32_t)buf[1] << 8) | ((int32_t)buf[2]);

    return (raw << 8) >> 8;
}

static uint8 spl06_is_pressure_ready(spl06_obj_t *spl06_obj)
{
    return (spl06_read_register(spl06_obj, SPL06_REG_MEAS_CFG) & SPL06_MEAS_PRS_RDY) ? 1U : 0U;
}

static uint8 spl06_is_temperature_ready(spl06_obj_t *spl06_obj)
{
    return (spl06_read_register(spl06_obj, SPL06_REG_MEAS_CFG) & SPL06_MEAS_TMP_RDY) ? 1U : 0U;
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

static float spl06_compensate_pressure(spl06_obj_t *spl06_obj, int32_t raw_p)
{
    float Praw_sc = (float)raw_p / SPL06_KP;
    return (float)spl06_obj->c00
           + Praw_sc * ((float)spl06_obj->c10 + Praw_sc * ((float)spl06_obj->c20 + Praw_sc * (float)spl06_obj->c30));
}

static float spl06_compensate_temperature(spl06_obj_t *spl06_obj, int32_t raw_t)
{
    float Traw_sc = (float)raw_t / SPL06_KT;

    return (float)spl06_obj->c0 * 0.5f + (float)spl06_obj->c1 * Traw_sc;
}

static void spl06_calibrate_initial_pressure(spl06_obj_t *spl06_obj)
{
    float pressure_sum = 0.0f;

    /* phase 1: 预热, 丢弃数据让传感器达到热平衡 */
    for (uint8 i = 0U; i < SPL06_CALIB_WARMUP_SAMPLES; i++)
    {
        while (!spl06_is_pressure_ready(spl06_obj)) {}
        spl06_read_raw_pressure(spl06_obj);
        spl06_read_raw_temperature(spl06_obj);
    }

    /* phase 2: 采集样本求平均作为地面基准 */
    for (uint8 i = 0U; i < SPL06_CALIB_AVG_SAMPLES; i++)
    {
        int32_t raw_p;
        while (!spl06_is_pressure_ready(spl06_obj)) {}
        raw_p = spl06_read_raw_pressure(spl06_obj);
        pressure_sum += spl06_compensate_pressure(spl06_obj, raw_p);
    }

    spl06_obj->initial_pressure = pressure_sum / (float)SPL06_CALIB_AVG_SAMPLES;
    spl06_obj->pressure = spl06_obj->initial_pressure;
    spl06_obj->filtered_pressure = spl06_obj->initial_pressure;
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
    spl06_obj.filtered_pressure = 0.0f;
    spl06_obj.updated = 0U;
    spl06_obj.data_valid = 0U;
    spl06_obj.is_initialized = 0U;

    soft_iic_init(&spl06_obj.iic_obj,
                  SPL06_IIC_ADDR,
                  (0U == delay) ? SPL06_DEFAULT_IIC_DELAY : delay,
                  (gpio_pin_enum)scl_pin,
                  (gpio_pin_enum)sda_pin);

    system_delay_ms(SPL06_POWER_ON_DELAY_MS);

    /* 芯片 ID 校验 */
    {
        uint8 chip_id = 0;
        chip_id = (uint8)spl06_read_register(&spl06_obj, SPL06_REG_ID);
        if (SPL06_CHIP_ID_EXPECTED != chip_id)
        {
            return spl06_obj;   /* is_initialized == 0, 调用方检查即可得知失败 */
        }
    }

    /* 软复位 + FIFO 清空 */
    spl06_write_register(&spl06_obj, SPL06_REG_RESET, SPL06_RESET_CMD);
    system_delay_ms(50);

    spl06_read_calibration_coefficients(&spl06_obj);

    /* 配置压力/温度测量参数 */
    spl06_write_register(&spl06_obj, SPL06_REG_PRS_CFG, SPL06_PRS_CFG_VAL);
    spl06_write_register(&spl06_obj, SPL06_REG_TMP_CFG, SPL06_TMP_CFG_VAL);
    /* PRC_32 > 8, 需使能测量结果右移 */
    spl06_write_register(&spl06_obj, SPL06_REG_CFG_REG,
                         SPL06_CFG_P_SHIFT | SPL06_CFG_T_SHIFT);
    spl06_write_register(&spl06_obj, SPL06_REG_MEAS_CFG, SPL06_MEAS_CTRL_CONT_PRESS_TEMP);

    system_delay_ms(10);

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
    pressure = spl06_compensate_pressure(spl06_obj, raw_p);

    spl06_obj->pressure = pressure;
    spl06_obj->temperature = spl06_compensate_temperature(spl06_obj, raw_t);

    /* 软件低通, 抑制残余噪声 */
    if (spl06_obj->filtered_pressure == 0.0f) {
        spl06_obj->filtered_pressure = pressure;
    } else {
        spl06_obj->filtered_pressure += SPL06_LPF_ALPHA * (pressure - spl06_obj->filtered_pressure);
    }

    /* 基准冻结: 开机校准后不再自动跟新. 需要归零调用 spl06_zero_altitude(). */

    spl06_obj->relative_altitude =
        spl06_pressure_to_altitude(spl06_obj->filtered_pressure, spl06_obj->initial_pressure);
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
    data.initial_pressure = spl06_obj->initial_pressure;
    data.valid = spl06_obj->data_valid;
    data.updated = spl06_obj->updated;

    if (NULL != updated)
    {
        *updated = spl06_obj->updated;
    }

    spl06_obj->updated = 0U;
    return data;
}

/* 压力 → 高度 (cm).  线性化 ISA: h = 8436*(P0-P)/P0 [m] = 843600*(P0-P)/P0 [cm] */
float spl06_pressure_to_altitude(float pressure, float ref_pressure) {
    return 843600.0f * (ref_pressure - pressure) / ref_pressure;
}

/* 当前位置高度归零: 将当前压力设为基准 */
void spl06_zero_altitude(device_handle_t *handle) {
    spl06_obj_t *obj = spl06_get_from_handle(handle);
    if (obj && obj->is_initialized && obj->data_valid) {
        obj->initial_pressure = obj->filtered_pressure;
        obj->relative_altitude = 0.0f;
    }
}

/* 用外部绝对高度参考（激光雷达等）持续校准气压基准，消除漂移 */
void spl06_calibrate_reference(device_handle_t *handle, float ref_height_cm, float alpha) {
    spl06_obj_t *obj = spl06_get_from_handle(handle);
    if (!obj || !obj->is_initialized || !obj->data_valid) return;
    if (alpha <= 0.0f || alpha > 1.0f) return;

    /* 反算: ref_height = 843600*(P0_new - P)/P0_new → P0_new = P*843600/(843600-ref_height) */
    float p0_new = obj->pressure * 843600.0f / (843600.0f - ref_height_cm);

    /* 低通滤波平滑基准压力 */
    obj->initial_pressure += alpha * (p0_new - obj->initial_pressure);
    obj->relative_altitude =
        spl06_pressure_to_altitude(obj->pressure, obj->initial_pressure);
}
