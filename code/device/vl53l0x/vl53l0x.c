#include "vl53l0x.h"

#include "zf_driver_delay.h"

#include <string.h>

#define VL53L0X_REG_SYSRANGE_START                          (0x00)
#define VL53L0X_REG_SYSTEM_SEQUENCE_CONFIG                  (0x01)
#define VL53L0X_REG_SYSTEM_INTERRUPT_CONFIG_GPIO            (0x0A)
#define VL53L0X_REG_SYSTEM_INTERRUPT_CLEAR                  (0x0B)
#define VL53L0X_REG_RESULT_INTERRUPT_STATUS                 (0x13)
#define VL53L0X_REG_RESULT_RANGE_STATUS                     (0x14)
#define VL53L0X_REG_PRE_RANGE_CONFIG_VCSEL_PERIOD           (0x50)
#define VL53L0X_REG_PRE_RANGE_CONFIG_TIMEOUT_MACROP_HI      (0x51)
#define VL53L0X_REG_FINAL_RANGE_CONFIG_MIN_COUNT_RATE_RTN_LIMIT (0x44)
#define VL53L0X_REG_FINAL_RANGE_CONFIG_VCSEL_PERIOD         (0x70)
#define VL53L0X_REG_FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI    (0x71)
#define VL53L0X_REG_MSRC_CONFIG_TIMEOUT_MACROP              (0x46)
#define VL53L0X_REG_MSRC_CONFIG                             (0x60)
#define VL53L0X_REG_GLOBAL_CONFIG_SPAD_ENABLES_REF_0        (0xB0)
#define VL53L0X_REG_GLOBAL_CONFIG_REF_EN_START_SELECT       (0xB6)
#define VL53L0X_REG_DYNAMIC_SPAD_NUM_REQUESTED_REF_SPAD     (0x4E)
#define VL53L0X_REG_DYNAMIC_SPAD_REF_EN_START_OFFSET        (0x4F)
#define VL53L0X_REG_GPIO_HV_MUX_ACTIVE_HIGH                 (0x84)
#define VL53L0X_REG_IO_VOLTAGE_CONFIG                       (0x89)
#define VL53L0X_REG_IDENTIFICATION_MODEL_ID                 (0xC0)

#define VL53L0X_INTERRUPT_GPIO_NEW_SAMPLE                   (0x04)
#define VL53L0X_DEFAULT_RATE_LIMIT_MCPS                     (0.25f)
#define VL53L0X_TIMEOUT_COUNT                               (0x00FF)
#define VL53L0X_MIN_TIMING_BUDGET_US                        (20000U)
#define VL53L0X_GET_START_OVERHEAD_US                       (1910U)
#define VL53L0X_SET_START_OVERHEAD_US                       (1320U)
#define VL53L0X_END_OVERHEAD_US                             (960U)
#define VL53L0X_TCC_OVERHEAD_US                             (590U)
#define VL53L0X_DSS_OVERHEAD_US                             (690U)
#define VL53L0X_MSRC_OVERHEAD_US                            (660U)
#define VL53L0X_PRERANGE_OVERHEAD_US                        (660U)
#define VL53L0X_FINAL_RANGE_OVERHEAD_US                     (550U)
#define VL53L0X_DECODE_VCSEL_PERIOD(x)                      (((x) + 1U) << 1U)
#define VL53L0X_CALC_MACRO_PERIOD(x)                        ((((uint32)2304U * (x) * 1655U) + 500U) / 1000U)
#define VL53L0X_REG_PAGE_SELECT                             (0xFF)
#define VL53L0X_REG_PRIVATE_ENABLE                          (0x80)
#define VL53L0X_REG_PRIVATE_REF_CTRL                        (0x81)
#define VL53L0X_REG_PRIVATE_SPAD_STATUS                     (0x83)
#define VL53L0X_REG_STANDARD_MODE                           (0x88)
#define VL53L0X_REG_STOP_VARIABLE                           (0x91)
#define VL53L0X_REG_SPAD_INFO_RESULT                        (0x92)
#define VL53L0X_REG_SPAD_INFO_QUERY                         (0x94)
#define VL53L0X_REG_PRIVATE_TUNING_8E                       (0x8E)

#define VL53L0X_VALUE_DISABLE                               (0x00)
#define VL53L0X_VALUE_ENABLE                                (0x01)
#define VL53L0X_VALUE_PAGE_0                                (0x00)
#define VL53L0X_VALUE_PAGE_1                                (0x01)
#define VL53L0X_VALUE_PAGE_6                                (0x06)
#define VL53L0X_VALUE_PAGE_7                                (0x07)
#define VL53L0X_VALUE_INTERRUPT_ACTIVE_LOW_MASK             (0x10)
#define VL53L0X_VALUE_MSRC_CONFIG_ENABLE_MASK               (0x12)
#define VL53L0X_VALUE_SEQUENCE_ALL                          (0xFF)
#define VL53L0X_VALUE_SEQUENCE_FINAL                        (0xE8)
#define VL53L0X_VALUE_SYSRANGE_BACKTOBACK                   (0x02)
#define VL53L0X_VALUE_SEQUENCE_PHASE_CAL                    (0x02)
#define VL53L0X_VALUE_VHV_CALIBRATION                       (0x40)
#define VL53L0X_VALUE_SPAD_INFO_QUERY                       (0x6B)
#define VL53L0X_VALUE_SPAD_REQUESTED_REF                    (0x2C)
#define VL53L0X_VALUE_REF_EN_START_SELECT                   (0xB4)
#define VL53L0X_VALUE_MODEL_ID                              (0xEE)

#define VL53L0X_SPAD_MAP_TOTAL_BITS                         (48U)
#define VL53L0X_SPAD_APERTURE_START_INDEX                   (12U)
#define VL53L0X_RESULT_RANGE_MM_OFFSET                      (10U)

typedef enum
{
    VL53L0X_VCSEL_PRE_RANGE = 0,
    VL53L0X_VCSEL_FINAL_RANGE = 1
} vl53l0x_vcsel_type_t;

typedef struct
{
    uint8 tcc;
    uint8 msrc;
    uint8 dss;
    uint8 pre_range;
    uint8 final_range;
} vl53l0x_sequence_enables_t;

typedef struct
{
    uint16 pre_range_vcsel_period_pclks;
    uint16 final_range_vcsel_period_pclks;
    uint16 msrc_dss_tcc_mclks;
    uint16 pre_range_mclks;
    uint16 final_range_mclks;
    uint32 msrc_dss_tcc_us;
    uint32 pre_range_us;
    uint32 final_range_us;
} vl53l0x_sequence_timeouts_t;

static void vl53l0x_write_reg(vl53l0x_obj_t *obj, uint8 reg, uint8 value)
{
    soft_iic_write_8bit_register(&obj->iic, reg, value);
}

static void vl53l0x_write_multi(vl53l0x_obj_t *obj, uint8 reg, const uint8 *data, uint32 len)
{
    soft_iic_write_8bit_registers(&obj->iic, reg, data, len);
}

static uint8 vl53l0x_read_reg(vl53l0x_obj_t *obj, uint8 reg)
{
    return soft_iic_read_8bit_register(&obj->iic, reg);
}

static void vl53l0x_read_multi(vl53l0x_obj_t *obj, uint8 reg, uint8 *data, uint32 len)
{
    soft_iic_read_8bit_registers(&obj->iic, reg, data, len);
}

static void vl53l0x_write_u16(vl53l0x_obj_t *obj, uint8 reg, uint16 value)
{
    uint8 data[2];

    data[0] = (uint8)(value >> 8);
    data[1] = (uint8)(value & 0xFFU);
    vl53l0x_write_multi(obj, reg, data, 2U);
}

static uint16 vl53l0x_read_u16(vl53l0x_obj_t *obj, uint8 reg)
{
    uint8 data[2];

    vl53l0x_read_multi(obj, reg, data, 2U);
    return (uint16)(((uint16)data[0] << 8) | data[1]);
}

static void vl53l0x_reset(vl53l0x_obj_t *obj)
{
    if (obj->xshut_pin == NC)
    {
        return;
    }

    gpio_low(obj->xshut_pin);
    system_delay_ms(10);
    gpio_high(obj->xshut_pin);
    system_delay_ms(10);
}

static uint32 vl53l0x_timeout_mclks_to_us(uint16 timeout_mclks, uint8 vcsel_period_pclks)
{
    uint32 macro_period_ns;

    macro_period_ns = VL53L0X_CALC_MACRO_PERIOD(vcsel_period_pclks);
    return ((uint32)timeout_mclks * macro_period_ns + (macro_period_ns / 2U)) / 1000U;
}

static uint32 vl53l0x_timeout_us_to_mclks(uint32 timeout_us, uint8 vcsel_period_pclks)
{
    uint32 macro_period_ns;

    macro_period_ns = VL53L0X_CALC_MACRO_PERIOD(vcsel_period_pclks);
    return ((timeout_us * 1000U) + (macro_period_ns / 2U)) / macro_period_ns;
}

static uint16 vl53l0x_decode_timeout(uint16 reg_value)
{
    return (uint16)(((reg_value & 0x00FFU) << ((reg_value & 0xFF00U) >> 8)) + 1U);
}

static uint16 vl53l0x_encode_timeout(uint16 timeout_mclks)
{
    uint32 ls_byte;
    uint16 ms_byte;

    if (timeout_mclks == 0U)
    {
        return 0U;
    }

    ls_byte = (uint32)timeout_mclks - 1U;
    ms_byte = 0U;
    while ((ls_byte & 0xFFFFFF00UL) != 0UL)
    {
        ls_byte >>= 1U;
        ++ms_byte;
    }

    return (uint16)((ms_byte << 8) | ((uint16)ls_byte & 0x00FFU));
}
static uint8 vl53l0x_get_spad_info(vl53l0x_obj_t *obj, uint8 *count, uint8 *type_is_aperture)
{
    uint8 tmp;
    uint16 loop_count;

    tmp = 0U;
    loop_count = 0U;

    vl53l0x_write_reg(obj, VL53L0X_REG_PRIVATE_ENABLE, VL53L0X_VALUE_ENABLE);
    vl53l0x_write_reg(obj, VL53L0X_REG_PAGE_SELECT, VL53L0X_VALUE_PAGE_1);
    vl53l0x_write_reg(obj, VL53L0X_REG_SYSRANGE_START, VL53L0X_VALUE_PAGE_0);
    vl53l0x_write_reg(obj, VL53L0X_REG_PAGE_SELECT, VL53L0X_VALUE_PAGE_6);
    tmp = vl53l0x_read_reg(obj, VL53L0X_REG_PRIVATE_SPAD_STATUS);
    vl53l0x_write_reg(obj, VL53L0X_REG_PRIVATE_SPAD_STATUS, (uint8)(tmp | VL53L0X_INTERRUPT_GPIO_NEW_SAMPLE));
    vl53l0x_write_reg(obj, VL53L0X_REG_PAGE_SELECT, VL53L0X_VALUE_PAGE_7);
    vl53l0x_write_reg(obj, VL53L0X_REG_PRIVATE_REF_CTRL, VL53L0X_VALUE_ENABLE);
    vl53l0x_write_reg(obj, VL53L0X_REG_PRIVATE_ENABLE, VL53L0X_VALUE_ENABLE);
    vl53l0x_write_reg(obj, VL53L0X_REG_SPAD_INFO_QUERY, VL53L0X_VALUE_SPAD_INFO_QUERY);
    vl53l0x_write_reg(obj, VL53L0X_REG_PRIVATE_SPAD_STATUS, VL53L0X_VALUE_DISABLE);

    tmp = 0x00;
    while ((tmp == 0x00U) || (tmp == 0xFFU))
    {
        system_delay_ms(1);
        tmp = vl53l0x_read_reg(obj, VL53L0X_REG_PRIVATE_SPAD_STATUS);
        if (loop_count++ > VL53L0X_TIMEOUT_COUNT)
        {
            return 0U;
        }
    }

    vl53l0x_write_reg(obj, 0x83, 0x01);
    tmp = vl53l0x_read_reg(obj, VL53L0X_REG_SPAD_INFO_RESULT);
    *count = (uint8)(tmp & 0x7FU);
    *type_is_aperture = (uint8)((tmp >> 7) & 0x01U);

    vl53l0x_write_reg(obj, VL53L0X_REG_PRIVATE_REF_CTRL, VL53L0X_VALUE_DISABLE);
    vl53l0x_write_reg(obj, VL53L0X_REG_PAGE_SELECT, VL53L0X_VALUE_PAGE_6);
    tmp = vl53l0x_read_reg(obj, VL53L0X_REG_PRIVATE_SPAD_STATUS);
    vl53l0x_write_reg(obj, VL53L0X_REG_PRIVATE_SPAD_STATUS, tmp);
    vl53l0x_write_reg(obj, VL53L0X_REG_PAGE_SELECT, VL53L0X_VALUE_PAGE_1);
    vl53l0x_write_reg(obj, VL53L0X_REG_SYSRANGE_START, VL53L0X_VALUE_ENABLE);
    vl53l0x_write_reg(obj, VL53L0X_REG_PAGE_SELECT, VL53L0X_VALUE_PAGE_0);
    vl53l0x_write_reg(obj, VL53L0X_REG_PRIVATE_ENABLE, VL53L0X_VALUE_DISABLE);

    return 1U;
}

static void vl53l0x_get_sequence_step_enables(vl53l0x_obj_t *obj, vl53l0x_sequence_enables_t *enables)
{
    uint8 sequence_config;

    sequence_config = vl53l0x_read_reg(obj, VL53L0X_REG_SYSTEM_SEQUENCE_CONFIG);
    enables->tcc = (uint8)((sequence_config >> 4) & 0x01U);
    enables->dss = (uint8)((sequence_config >> 3) & 0x01U);
    enables->msrc = (uint8)((sequence_config >> 2) & 0x01U);
    enables->pre_range = (uint8)((sequence_config >> 6) & 0x01U);
    enables->final_range = (uint8)((sequence_config >> 7) & 0x01U);
}

static uint8 vl53l0x_get_vcsel_pulse_period(vl53l0x_obj_t *obj, vl53l0x_vcsel_type_t type)
{
    if (type == VL53L0X_VCSEL_PRE_RANGE)
    {
        return (uint8)VL53L0X_DECODE_VCSEL_PERIOD(vl53l0x_read_reg(obj, VL53L0X_REG_PRE_RANGE_CONFIG_VCSEL_PERIOD));
    }

    return (uint8)VL53L0X_DECODE_VCSEL_PERIOD(vl53l0x_read_reg(obj, VL53L0X_REG_FINAL_RANGE_CONFIG_VCSEL_PERIOD));
}

static void vl53l0x_get_sequence_step_timeouts(vl53l0x_obj_t *obj,
                                               const vl53l0x_sequence_enables_t *enables,
                                               vl53l0x_sequence_timeouts_t *timeouts)
{
    uint8 reg_buffer[2];
    uint16 reg_value;

    timeouts->pre_range_vcsel_period_pclks = vl53l0x_get_vcsel_pulse_period(obj, VL53L0X_VCSEL_PRE_RANGE);
    timeouts->msrc_dss_tcc_mclks = (uint16)vl53l0x_read_reg(obj, VL53L0X_REG_MSRC_CONFIG_TIMEOUT_MACROP) + 1U;
    timeouts->msrc_dss_tcc_us = vl53l0x_timeout_mclks_to_us(timeouts->msrc_dss_tcc_mclks,
                                                            (uint8)timeouts->pre_range_vcsel_period_pclks);

    vl53l0x_read_multi(obj, VL53L0X_REG_PRE_RANGE_CONFIG_TIMEOUT_MACROP_HI, reg_buffer, 2U);
    reg_value = (uint16)(((uint16)reg_buffer[0] << 8) | reg_buffer[1]);
    timeouts->pre_range_mclks = vl53l0x_decode_timeout(reg_value);
    timeouts->pre_range_us = vl53l0x_timeout_mclks_to_us(timeouts->pre_range_mclks,
                                                         (uint8)timeouts->pre_range_vcsel_period_pclks);

    timeouts->final_range_vcsel_period_pclks = vl53l0x_get_vcsel_pulse_period(obj, VL53L0X_VCSEL_FINAL_RANGE);
    vl53l0x_read_multi(obj, VL53L0X_REG_FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI, reg_buffer, 2U);
    reg_value = (uint16)(((uint16)reg_buffer[0] << 8) | reg_buffer[1]);
    timeouts->final_range_mclks = vl53l0x_decode_timeout(reg_value);
    if (enables->pre_range != 0U)
    {
        timeouts->final_range_mclks = (uint16)(timeouts->final_range_mclks - timeouts->pre_range_mclks);
    }
    timeouts->final_range_us = vl53l0x_timeout_mclks_to_us(timeouts->final_range_mclks,
                                                           (uint8)timeouts->final_range_vcsel_period_pclks);
}

static uint8 vl53l0x_perform_single_ref_calibration(vl53l0x_obj_t *obj, uint8 vhv_init_byte)
{
    uint8 data;
    uint16 loop_count;

    data = 0U;
    loop_count = 0U;
    vl53l0x_write_reg(obj, VL53L0X_REG_SYSRANGE_START, (uint8)(VL53L0X_VALUE_ENABLE | vhv_init_byte));
    data = vl53l0x_read_reg(obj, VL53L0X_REG_MSRC_CONFIG_TIMEOUT_MACROP);
    while ((data & 0x07U) == 0U)
    {
        system_delay_ms(1);
        data = vl53l0x_read_reg(obj, VL53L0X_REG_MSRC_CONFIG_TIMEOUT_MACROP);
        if (loop_count++ > VL53L0X_TIMEOUT_COUNT)
        {
            return 0U;
        }
    }

    vl53l0x_write_reg(obj, VL53L0X_REG_SYSTEM_INTERRUPT_CLEAR, VL53L0X_VALUE_ENABLE);
    vl53l0x_write_reg(obj, VL53L0X_REG_SYSRANGE_START, VL53L0X_VALUE_DISABLE);
    return 1U;
}

static void vl53l0x_set_signal_rate_limit(vl53l0x_obj_t *obj, float limit_mcps)
{
    uint16 limit_value;

    if (limit_mcps < 0.0f)
    {
        limit_mcps = 0.0f;
    }
    if (limit_mcps > 511.99f)
    {
        limit_mcps = 511.99f;
    }

    limit_value = (uint16)(limit_mcps * 128.0f);
    vl53l0x_write_u16(obj, VL53L0X_REG_FINAL_RANGE_CONFIG_MIN_COUNT_RATE_RTN_LIMIT, limit_value);
}

static uint8 vl53l0x_set_measurement_timing_budget(vl53l0x_obj_t *obj, uint32 budget_us)
{
    vl53l0x_sequence_enables_t enables;
    vl53l0x_sequence_timeouts_t timeouts;
    uint32 used_budget_us;
    uint32 final_range_timeout_us;
    uint16 final_range_timeout_mclks;
    uint16 timeout_value;

    if (budget_us < VL53L0X_MIN_TIMING_BUDGET_US)
    {
        return 0U;
    }

    used_budget_us = VL53L0X_SET_START_OVERHEAD_US + VL53L0X_END_OVERHEAD_US;
    vl53l0x_get_sequence_step_enables(obj, &enables);
    vl53l0x_get_sequence_step_timeouts(obj, &enables, &timeouts);

    if (enables.tcc != 0U)
    {
        used_budget_us += timeouts.msrc_dss_tcc_us + VL53L0X_TCC_OVERHEAD_US;
    }
    if (enables.dss != 0U)
    {
        used_budget_us += 2U * (timeouts.msrc_dss_tcc_us + VL53L0X_DSS_OVERHEAD_US);
    }
    else if (enables.msrc != 0U)
    {
        used_budget_us += timeouts.msrc_dss_tcc_us + VL53L0X_MSRC_OVERHEAD_US;
    }
    if (enables.pre_range != 0U)
    {
        used_budget_us += timeouts.pre_range_us + VL53L0X_PRERANGE_OVERHEAD_US;
    }
    if (enables.final_range == 0U)
    {
        return 1U;
    }

    used_budget_us += VL53L0X_FINAL_RANGE_OVERHEAD_US;
    if (used_budget_us > budget_us)
    {
        return 0U;
    }

    final_range_timeout_us = budget_us - used_budget_us;
    final_range_timeout_mclks = (uint16)vl53l0x_timeout_us_to_mclks(final_range_timeout_us,
                                                                    (uint8)timeouts.final_range_vcsel_period_pclks);
    if (enables.pre_range != 0U)
    {
        final_range_timeout_mclks = (uint16)(final_range_timeout_mclks + timeouts.pre_range_mclks);
    }

    timeout_value = vl53l0x_encode_timeout(final_range_timeout_mclks);
    vl53l0x_write_u16(obj, VL53L0X_REG_FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI, timeout_value);
    return 1U;
}

static uint32 vl53l0x_get_measurement_timing_budget(vl53l0x_obj_t *obj)
{
    vl53l0x_sequence_enables_t enables;
    vl53l0x_sequence_timeouts_t timeouts;
    uint32 budget_us;

    budget_us = VL53L0X_GET_START_OVERHEAD_US + VL53L0X_END_OVERHEAD_US;
    vl53l0x_get_sequence_step_enables(obj, &enables);
    vl53l0x_get_sequence_step_timeouts(obj, &enables, &timeouts);

    if (enables.tcc != 0U)
    {
        budget_us += timeouts.msrc_dss_tcc_us + VL53L0X_TCC_OVERHEAD_US;
    }
    if (enables.dss != 0U)
    {
        budget_us += 2U * (timeouts.msrc_dss_tcc_us + VL53L0X_DSS_OVERHEAD_US);
    }
    else if (enables.msrc != 0U)
    {
        budget_us += timeouts.msrc_dss_tcc_us + VL53L0X_MSRC_OVERHEAD_US;
    }
    if (enables.pre_range != 0U)
    {
        budget_us += timeouts.pre_range_us + VL53L0X_PRERANGE_OVERHEAD_US;
    }
    if (enables.final_range != 0U)
    {
        budget_us += timeouts.final_range_us + VL53L0X_FINAL_RANGE_OVERHEAD_US;
    }

    return budget_us;
}

static void vl53l0x_restore_stop_variable(vl53l0x_obj_t *obj)
{
    vl53l0x_write_reg(obj, VL53L0X_REG_PRIVATE_ENABLE, VL53L0X_VALUE_ENABLE);
    vl53l0x_write_reg(obj, VL53L0X_REG_PAGE_SELECT, VL53L0X_VALUE_PAGE_1);
    vl53l0x_write_reg(obj, VL53L0X_REG_SYSRANGE_START, VL53L0X_VALUE_PAGE_0);
    vl53l0x_write_reg(obj, VL53L0X_REG_STOP_VARIABLE, obj->stop_variable);
    vl53l0x_write_reg(obj, VL53L0X_REG_SYSRANGE_START, VL53L0X_VALUE_ENABLE);
    vl53l0x_write_reg(obj, VL53L0X_REG_PAGE_SELECT, VL53L0X_VALUE_PAGE_0);
    vl53l0x_write_reg(obj, VL53L0X_REG_PRIVATE_ENABLE, VL53L0X_VALUE_DISABLE);
}

static void vl53l0x_load_default_config(vl53l0x_obj_t *obj)
{
    vl53l0x_write_reg(obj, VL53L0X_REG_PAGE_SELECT, VL53L0X_VALUE_PAGE_1);
    vl53l0x_write_reg(obj, VL53L0X_REG_SYSRANGE_START, VL53L0X_VALUE_PAGE_0);
    vl53l0x_write_reg(obj, VL53L0X_REG_PAGE_SELECT, VL53L0X_VALUE_PAGE_0);
    vl53l0x_write_reg(obj, 0x09, 0x00);
    vl53l0x_write_reg(obj, 0x10, 0x00);
    vl53l0x_write_reg(obj, 0x11, 0x00);
    vl53l0x_write_reg(obj, 0x24, 0x01);
    vl53l0x_write_reg(obj, 0x25, 0xFF);
    vl53l0x_write_reg(obj, 0x75, 0x00);
    vl53l0x_write_reg(obj, VL53L0X_REG_PAGE_SELECT, VL53L0X_VALUE_PAGE_1);
    vl53l0x_write_reg(obj, 0x4E, 0x2C);
    vl53l0x_write_reg(obj, 0x48, 0x00);
    vl53l0x_write_reg(obj, 0x30, 0x20);
    vl53l0x_write_reg(obj, VL53L0X_REG_PAGE_SELECT, VL53L0X_VALUE_PAGE_0);
    vl53l0x_write_reg(obj, 0x30, 0x09);
    vl53l0x_write_reg(obj, 0x54, 0x00);
    vl53l0x_write_reg(obj, 0x31, 0x04);
    vl53l0x_write_reg(obj, 0x32, 0x03);
    vl53l0x_write_reg(obj, 0x40, 0x83);
    vl53l0x_write_reg(obj, 0x46, 0x25);
    vl53l0x_write_reg(obj, 0x60, 0x00);
    vl53l0x_write_reg(obj, 0x27, 0x00);
    vl53l0x_write_reg(obj, 0x50, 0x06);
    vl53l0x_write_reg(obj, 0x51, 0x00);
    vl53l0x_write_reg(obj, 0x52, 0x96);
    vl53l0x_write_reg(obj, 0x56, 0x08);
    vl53l0x_write_reg(obj, 0x57, 0x30);
    vl53l0x_write_reg(obj, 0x61, 0x00);
    vl53l0x_write_reg(obj, 0x62, 0x00);
    vl53l0x_write_reg(obj, 0x64, 0x00);
    vl53l0x_write_reg(obj, 0x65, 0x00);
    vl53l0x_write_reg(obj, 0x66, 0xA0);
    vl53l0x_write_reg(obj, VL53L0X_REG_PAGE_SELECT, VL53L0X_VALUE_PAGE_1);
    vl53l0x_write_reg(obj, 0x22, 0x32);
    vl53l0x_write_reg(obj, 0x47, 0x14);
    vl53l0x_write_reg(obj, 0x49, 0xFF);
    vl53l0x_write_reg(obj, 0x4A, 0x00);
    vl53l0x_write_reg(obj, VL53L0X_REG_PAGE_SELECT, VL53L0X_VALUE_PAGE_0);
    vl53l0x_write_reg(obj, 0x7A, 0x0A);
    vl53l0x_write_reg(obj, 0x7B, 0x00);
    vl53l0x_write_reg(obj, 0x78, 0x21);
    vl53l0x_write_reg(obj, VL53L0X_REG_PAGE_SELECT, VL53L0X_VALUE_PAGE_1);
    vl53l0x_write_reg(obj, 0x23, 0x34);
    vl53l0x_write_reg(obj, 0x42, 0x00);
    vl53l0x_write_reg(obj, 0x44, 0xFF);
    vl53l0x_write_reg(obj, 0x45, 0x26);
    vl53l0x_write_reg(obj, 0x46, 0x05);
    vl53l0x_write_reg(obj, 0x40, 0x40);
    vl53l0x_write_reg(obj, 0x0E, 0x06);
    vl53l0x_write_reg(obj, 0x20, 0x1A);
    vl53l0x_write_reg(obj, 0x43, 0x40);
    vl53l0x_write_reg(obj, VL53L0X_REG_PAGE_SELECT, VL53L0X_VALUE_PAGE_0);
    vl53l0x_write_reg(obj, 0x34, 0x03);
    vl53l0x_write_reg(obj, 0x35, 0x44);
    vl53l0x_write_reg(obj, VL53L0X_REG_PAGE_SELECT, VL53L0X_VALUE_PAGE_1);
    vl53l0x_write_reg(obj, 0x31, 0x04);
    vl53l0x_write_reg(obj, 0x4B, 0x09);
    vl53l0x_write_reg(obj, 0x4C, 0x05);
    vl53l0x_write_reg(obj, 0x4D, 0x04);
    vl53l0x_write_reg(obj, VL53L0X_REG_PAGE_SELECT, VL53L0X_VALUE_PAGE_0);
    vl53l0x_write_reg(obj, 0x44, 0x00);
    vl53l0x_write_reg(obj, 0x45, 0x20);
    vl53l0x_write_reg(obj, 0x47, 0x08);
    vl53l0x_write_reg(obj, 0x48, 0x28);
    vl53l0x_write_reg(obj, 0x67, 0x00);
    vl53l0x_write_reg(obj, 0x70, 0x04);
    vl53l0x_write_reg(obj, 0x71, 0x01);
    vl53l0x_write_reg(obj, 0x72, 0xFE);
    vl53l0x_write_reg(obj, 0x76, 0x00);
    vl53l0x_write_reg(obj, 0x77, 0x00);
    vl53l0x_write_reg(obj, VL53L0X_REG_PAGE_SELECT, VL53L0X_VALUE_PAGE_1);
    vl53l0x_write_reg(obj, 0x0D, 0x01);
    vl53l0x_write_reg(obj, VL53L0X_REG_PAGE_SELECT, VL53L0X_VALUE_PAGE_0);
    vl53l0x_write_reg(obj, VL53L0X_REG_PRIVATE_ENABLE, VL53L0X_VALUE_ENABLE);
    vl53l0x_write_reg(obj, 0x01, 0xF8);
    vl53l0x_write_reg(obj, VL53L0X_REG_PAGE_SELECT, VL53L0X_VALUE_PAGE_1);
    vl53l0x_write_reg(obj, VL53L0X_REG_PRIVATE_TUNING_8E, VL53L0X_VALUE_ENABLE);
    vl53l0x_write_reg(obj, VL53L0X_REG_SYSRANGE_START, VL53L0X_VALUE_ENABLE);
    vl53l0x_write_reg(obj, VL53L0X_REG_PAGE_SELECT, VL53L0X_VALUE_PAGE_0);
    vl53l0x_write_reg(obj, VL53L0X_REG_PRIVATE_ENABLE, VL53L0X_VALUE_DISABLE);
}

vl53l0x_obj_t vl53l0x_init(gpio_pin_enum scl_pin,
                           gpio_pin_enum sda_pin,
                           gpio_pin_enum xshut_pin,
                           uint8 address,
                           uint32 soft_iic_delay)
{
    vl53l0x_obj_t obj;
    uint8 spad_count;
    uint8 spad_type_is_aperture;
    uint8 ref_spad_map[6];
    uint8 first_spad_to_enable;
    uint8 enabled_spads;
    uint8 i;
    uint8 model_id;
    uint8 reg_value;
    uint32 timing_budget_us;

    memset(&obj, 0, sizeof(obj));
    obj.address = (address == 0U) ? VL53L0X_DEFAULT_ADDRESS : address;
    obj.xshut_pin = xshut_pin;
    obj.mode = VL53L0X_MODE_DEFAULT;
    obj.last_range_status = 0xFFU;

    soft_iic_init(&obj.iic,
                  obj.address,
                  (soft_iic_delay == 0U) ? VL53L0X_DEFAULT_IIC_DELAY : soft_iic_delay,
                  scl_pin,
                  sda_pin);

    if (xshut_pin != NC)
    {
        gpio_init(xshut_pin, GPO, GPIO_HIGH, GPO_PUSH_PULL);
    }
    vl53l0x_reset(&obj);
    system_delay_ms(50);

    model_id = vl53l0x_read_reg(&obj, VL53L0X_REG_IDENTIFICATION_MODEL_ID);
    if (model_id != VL53L0X_VALUE_MODEL_ID)
    {
        return obj;
    }

    reg_value = vl53l0x_read_reg(&obj, VL53L0X_REG_IO_VOLTAGE_CONFIG);
    vl53l0x_write_reg(&obj, VL53L0X_REG_IO_VOLTAGE_CONFIG, (uint8)(reg_value | 0x01U));
    vl53l0x_write_reg(&obj, VL53L0X_REG_STANDARD_MODE, VL53L0X_VALUE_DISABLE);
    vl53l0x_write_reg(&obj, VL53L0X_REG_PRIVATE_ENABLE, VL53L0X_VALUE_ENABLE);
    vl53l0x_write_reg(&obj, VL53L0X_REG_PAGE_SELECT, VL53L0X_VALUE_PAGE_1);
    vl53l0x_write_reg(&obj, VL53L0X_REG_SYSRANGE_START, VL53L0X_VALUE_PAGE_0);
    obj.stop_variable = vl53l0x_read_reg(&obj, VL53L0X_REG_STOP_VARIABLE);
    vl53l0x_write_reg(&obj, VL53L0X_REG_SYSRANGE_START, VL53L0X_VALUE_ENABLE);
    vl53l0x_write_reg(&obj, VL53L0X_REG_PAGE_SELECT, VL53L0X_VALUE_PAGE_0);
    vl53l0x_write_reg(&obj, VL53L0X_REG_PRIVATE_ENABLE, VL53L0X_VALUE_DISABLE);

    reg_value = vl53l0x_read_reg(&obj, VL53L0X_REG_MSRC_CONFIG);
    vl53l0x_write_reg(&obj, VL53L0X_REG_MSRC_CONFIG, (uint8)(reg_value | VL53L0X_VALUE_MSRC_CONFIG_ENABLE_MASK));
    vl53l0x_set_signal_rate_limit(&obj, VL53L0X_DEFAULT_RATE_LIMIT_MCPS);
    vl53l0x_write_reg(&obj, VL53L0X_REG_SYSTEM_SEQUENCE_CONFIG, VL53L0X_VALUE_SEQUENCE_ALL);

    if (!vl53l0x_get_spad_info(&obj, &spad_count, &spad_type_is_aperture))
    {
        return obj;
    }

    memset(ref_spad_map, 0, sizeof(ref_spad_map));
    vl53l0x_read_multi(&obj, VL53L0X_REG_GLOBAL_CONFIG_SPAD_ENABLES_REF_0, ref_spad_map, 6U);
    vl53l0x_write_reg(&obj, VL53L0X_REG_PAGE_SELECT, VL53L0X_VALUE_PAGE_1);
    vl53l0x_write_reg(&obj, VL53L0X_REG_DYNAMIC_SPAD_REF_EN_START_OFFSET, VL53L0X_VALUE_DISABLE);
    vl53l0x_write_reg(&obj, VL53L0X_REG_DYNAMIC_SPAD_NUM_REQUESTED_REF_SPAD, VL53L0X_VALUE_SPAD_REQUESTED_REF);
    vl53l0x_write_reg(&obj, VL53L0X_REG_PAGE_SELECT, VL53L0X_VALUE_PAGE_0);
    vl53l0x_write_reg(&obj, VL53L0X_REG_GLOBAL_CONFIG_REF_EN_START_SELECT, VL53L0X_VALUE_REF_EN_START_SELECT);

    first_spad_to_enable = (spad_type_is_aperture != 0U) ? VL53L0X_SPAD_APERTURE_START_INDEX : 0U;
    enabled_spads = 0U;
    for (i = 0U; i < VL53L0X_SPAD_MAP_TOTAL_BITS; ++i)
    {
        if ((i < first_spad_to_enable) || (enabled_spads >= spad_count))
        {
            ref_spad_map[i / 8U] &= (uint8)~(1U << (i % 8U));
        }
        else if (((ref_spad_map[i / 8U] >> (i % 8U)) & 0x01U) != 0U)
        {
            ++enabled_spads;
        }
    }
    vl53l0x_write_multi(&obj, VL53L0X_REG_GLOBAL_CONFIG_SPAD_ENABLES_REF_0, ref_spad_map, 6U);

    vl53l0x_load_default_config(&obj);
    vl53l0x_write_reg(&obj, VL53L0X_REG_SYSTEM_INTERRUPT_CONFIG_GPIO, VL53L0X_INTERRUPT_GPIO_NEW_SAMPLE);
    reg_value = vl53l0x_read_reg(&obj, VL53L0X_REG_GPIO_HV_MUX_ACTIVE_HIGH);
    vl53l0x_write_reg(&obj, VL53L0X_REG_GPIO_HV_MUX_ACTIVE_HIGH, (uint8)(reg_value & (uint8)~VL53L0X_VALUE_INTERRUPT_ACTIVE_LOW_MASK));
    vl53l0x_write_reg(&obj, VL53L0X_REG_SYSTEM_INTERRUPT_CLEAR, VL53L0X_VALUE_ENABLE);

    timing_budget_us = vl53l0x_get_measurement_timing_budget(&obj);
    vl53l0x_write_reg(&obj, VL53L0X_REG_SYSTEM_SEQUENCE_CONFIG, VL53L0X_VALUE_SEQUENCE_FINAL);
    if (!vl53l0x_set_measurement_timing_budget(&obj, timing_budget_us))
    {
        return obj;
    }
    vl53l0x_write_reg(&obj, VL53L0X_REG_SYSTEM_SEQUENCE_CONFIG, VL53L0X_VALUE_ENABLE);
    if (!vl53l0x_perform_single_ref_calibration(&obj, VL53L0X_VALUE_VHV_CALIBRATION))
    {
        return obj;
    }
    vl53l0x_write_reg(&obj, VL53L0X_REG_SYSTEM_SEQUENCE_CONFIG, VL53L0X_VALUE_SEQUENCE_PHASE_CAL);
    if (!vl53l0x_perform_single_ref_calibration(&obj, VL53L0X_VALUE_DISABLE))
    {
        return obj;
    }
    vl53l0x_write_reg(&obj, VL53L0X_REG_SYSTEM_SEQUENCE_CONFIG, VL53L0X_VALUE_SEQUENCE_FINAL);
    vl53l0x_restore_stop_variable(&obj);

    obj.status = 1U;
    vl53l0x_start_continuous(&obj);
    return obj;
}

uint8 vl53l0x_start_continuous(vl53l0x_obj_t *obj)
{
    if ((obj == NULL) || (obj->status == 0U))
    {
        return 0U;
    }

    vl53l0x_restore_stop_variable(obj);
    vl53l0x_write_reg(obj, VL53L0X_REG_SYSTEM_INTERRUPT_CLEAR, VL53L0X_VALUE_ENABLE);
    vl53l0x_write_reg(obj, VL53L0X_REG_SYSRANGE_START, VL53L0X_VALUE_SYSRANGE_BACKTOBACK);
    obj->continuous_mode = 1U;
    return 1U;
}

uint8 vl53l0x_stop_continuous(vl53l0x_obj_t *obj)
{
    if ((obj == NULL) || (obj->status == 0U))
    {
        return 0U;
    }

    vl53l0x_write_reg(obj, VL53L0X_REG_SYSRANGE_START, VL53L0X_VALUE_DISABLE);
    vl53l0x_write_reg(obj, VL53L0X_REG_SYSTEM_INTERRUPT_CLEAR, VL53L0X_VALUE_ENABLE);
    obj->continuous_mode = 0U;
    return 1U;
}

uint8 vl53l0x_data_ready(vl53l0x_obj_t *obj)
{
    uint8 status;

    if ((obj == NULL) || (obj->status == 0U))
    {
        return 0U;
    }

    status = vl53l0x_read_reg(obj, VL53L0X_REG_RESULT_INTERRUPT_STATUS);
    return ((status & 0x07U) != 0U) ? 1U : 0U;
}

uint8 vl53l0x_read(vl53l0x_obj_t *obj, uint16 *distance_mm, uint8 *range_status)
{
    uint8 status_reg;

    if ((obj == NULL) || (obj->status == 0U) || (distance_mm == NULL) || (range_status == NULL))
    {
        return 0U;
    }
    if (!vl53l0x_data_ready(obj))
    {
        return 0U;
    }

    status_reg = vl53l0x_read_reg(obj, VL53L0X_REG_RESULT_RANGE_STATUS);
    *distance_mm = vl53l0x_read_u16(obj, (uint8)(VL53L0X_REG_RESULT_RANGE_STATUS + VL53L0X_RESULT_RANGE_MM_OFFSET));
    *range_status = (uint8)((status_reg >> 4) & 0x0FU);

    obj->last_distance_mm = *distance_mm;
    obj->last_range_status = *range_status;
    vl53l0x_write_reg(obj, VL53L0X_REG_SYSTEM_INTERRUPT_CLEAR, VL53L0X_VALUE_ENABLE);
    return 1U;
}

uint8 vl53l0x_read_full(vl53l0x_obj_t *obj, vl53l0x_data_t *data)
{
    uint8 raw[12];

    if ((obj == NULL) || (obj->status == 0U) || (data == NULL))
    {
        return 0U;
    }
    if (!vl53l0x_data_ready(obj))
    {
        return 0U;
    }

    vl53l0x_read_multi(obj, VL53L0X_REG_RESULT_RANGE_STATUS, raw, 12U);
    data->range_status = (uint8)((raw[0] >> 4) & 0x0FU);
    data->signal_rate = (uint16)(((uint16)raw[6] << 8) | raw[7]);
    data->ambient_rate = (uint16)(((uint16)raw[8] << 8) | raw[9]);
    data->distance_mm = (uint16)(((uint16)raw[10] << 8) | raw[11]);

    obj->last_distance_mm = data->distance_mm;
    obj->last_range_status = data->range_status;
    vl53l0x_write_reg(obj, VL53L0X_REG_SYSTEM_INTERRUPT_CLEAR, VL53L0X_VALUE_ENABLE);
    return 1U;
}

uint8 vl53l0x_set_mode(vl53l0x_obj_t *obj, uint8 mode)
{
    if ((obj == NULL) || (obj->status == 0U))
    {
        return 0U;
    }

    vl53l0x_stop_continuous(obj);

    switch (mode)
    {
    case VL53L0X_MODE_HIGH_ACCURACY:
        vl53l0x_set_signal_rate_limit(obj, VL53L0X_DEFAULT_RATE_LIMIT_MCPS);
        vl53l0x_write_reg(obj, VL53L0X_REG_PRE_RANGE_CONFIG_VCSEL_PERIOD, 12U);
        vl53l0x_write_reg(obj, VL53L0X_REG_FINAL_RANGE_CONFIG_VCSEL_PERIOD, 8U);
        vl53l0x_write_u16(obj, VL53L0X_REG_PRE_RANGE_CONFIG_TIMEOUT_MACROP_HI, 0x0064U);
        vl53l0x_write_u16(obj, VL53L0X_REG_FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI, 0x008CU);
        break;

    case VL53L0X_MODE_LONG_RANGE:
        vl53l0x_set_signal_rate_limit(obj, 0.10f);
        vl53l0x_write_reg(obj, VL53L0X_REG_PRE_RANGE_CONFIG_VCSEL_PERIOD, 18U);
        vl53l0x_write_reg(obj, VL53L0X_REG_FINAL_RANGE_CONFIG_VCSEL_PERIOD, 14U);
        vl53l0x_write_u16(obj, VL53L0X_REG_PRE_RANGE_CONFIG_TIMEOUT_MACROP_HI, 0x00C8U);
        vl53l0x_write_u16(obj, VL53L0X_REG_FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI, 0x00F0U);
        break;

    case VL53L0X_MODE_HIGH_SPEED:
        vl53l0x_set_signal_rate_limit(obj, VL53L0X_DEFAULT_RATE_LIMIT_MCPS);
        vl53l0x_write_u16(obj, VL53L0X_REG_PRE_RANGE_CONFIG_TIMEOUT_MACROP_HI, 0x0014U);
        vl53l0x_write_u16(obj, VL53L0X_REG_FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI, 0x0028U);
        break;

    case VL53L0X_MODE_DEFAULT:
    default:
        vl53l0x_set_signal_rate_limit(obj, VL53L0X_DEFAULT_RATE_LIMIT_MCPS);
        break;
    }

    obj->mode = mode;
    return vl53l0x_start_continuous(obj);
}
