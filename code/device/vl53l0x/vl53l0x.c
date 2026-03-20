#include "system/log/system_log.h"
#include "zf_driver_delay.h"
#include "zf_driver_exti.h"
#include "zf_driver_soft_iic.h"
#include "vl53l0x.h"
#include <string.h>

static soft_iic_info_struct vl53l0x_iic_struct;        // 定义软件IIC结构体

#define vl53l0x_write_array(data, len)          (soft_iic_write_8bit_array(&vl53l0x_iic_struct, (data), (len)))
#define vl53l0x_write_register(reg, data)       (soft_iic_write_8bit_register(&vl53l0x_iic_struct, (reg), (data)))
#define vl53l0x_read_register(reg)              (soft_iic_read_8bit_register(&vl53l0x_iic_struct, (reg)))
#define vl53l0x_read_registers(reg, data, len)  (soft_iic_read_8bit_registers(&vl53l0x_iic_struct, (reg), (data), (len)))

static uint8 vl53l0x_update_measurement(vl53l0x_obj_t *sensor);

// 这个速率表示从目标反射并被设备检测到的信号的振幅
// 设置此限制可以确定传感器报告有效读数所需的最小测量值
// 设置一个较低的限制可以增加传感器的测量范围
// 但似乎也增加了 <由于来自目标以外的物体的不需要的反射导致> 得到不准确读数的可能性
// 默认为 0.25 MCPS 可预设范围为 0 - 511.99
#define VL53L0X_DEFAULT_RATE_LIMIT  (0.25)

// 从寄存器数据解码 PCLKs 中 VCSEL (vertical cavity surface emitting laser) 的脉宽周期
#define decode_vcsel_period(reg_val)            (((reg_val) + 1) << 1)

// 从 PCLK 中的 VCSEL 周期计算宏周期 (以 *纳秒为单位)
// PLL_period_ps = 1655
// macro_period_vclks = 2304
#define calc_macro_period(vcsel_period_pclks)   ((((uint32)2304 * (vcsel_period_pclks) * 1655) + 500) / 1000)

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     获取设备 SPAD 信息
// 参数说明     index           索引
// 参数说明     type            类型值
// 返回参数     uint8           是否成功 0-成功 1-失败
// 使用示例     vl53l0x_get_spad_info(index, type_is_aperture);
// 备注信息
//-------------------------------------------------------------------------------------------------------------------
static uint8 vl53l0x_get_spad_info (uint8 *index, uint8 *type_is_aperture)
{
    uint8 tmp = 0;
    uint8 return_state = 0;
    volatile uint16 loop_count = 0;

    do
    {
        vl53l0x_write_register(0x80, 0x01);
        vl53l0x_write_register(0xFF, 0x01);
        vl53l0x_write_register(0x00, 0x00);

        vl53l0x_write_register(0xFF, 0x06);
        vl53l0x_read_registers(0x83, &tmp, 1);
        vl53l0x_write_register(0x83, tmp | 0x04);
        vl53l0x_write_register(0xFF, 0x07);
        vl53l0x_write_register(0x81, 0x01);

        vl53l0x_write_register(0x80, 0x01);

        vl53l0x_write_register(0x94, 0x6b);
        vl53l0x_write_register(0x83, 0x00);

        tmp = 0x00;
        while(0x00 == tmp || 0xFF == tmp)
        {
            system_delay_ms(1);
            vl53l0x_read_registers(0x83, &tmp, 1);
            if(VL53L0X_TIMEOUT_COUNT < loop_count ++)
            {
                return_state = 1;
                break;
            }

        }
        if(return_state)
        {
            break;
        }
        vl53l0x_write_register(0x83, 0x01);
        vl53l0x_read_registers(0x92, &tmp, 1);

        *index = tmp & 0x7f;
        *type_is_aperture = (tmp >> 7) & 0x01;

        vl53l0x_write_register(0x81, 0x00);
        vl53l0x_write_register(0xFF, 0x06);
        vl53l0x_read_registers(0x83, &tmp, 1);
        vl53l0x_write_register(0x83, tmp);
        vl53l0x_write_register(0xFF, 0x01);
        vl53l0x_write_register(0x00, 0x01);

        vl53l0x_write_register(0xFF, 0x00);
        vl53l0x_write_register(0x80, 0x00);
    }while(0);

    return return_state;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     将超时数值从 MCLKs 转换到对应的 ms
// 参数说明     timeout_period_mclks    超时周期 MCLKs
// 参数说明     vcsel_period_pclks      PCLK 值
// 返回参数     uint32                  返回超时数值
// 使用示例     vl53l0x_timeout_mclks_to_microseconds(timeout_period_mclks, vcsel_period_pclks);
// 备注信息     将序列步骤超时从具有给定 VCSEL 周期的 MCLK (以 PCLK 为单位)转换为微秒
//-------------------------------------------------------------------------------------------------------------------
static uint32 vl53l0x_timeout_mclks_to_microseconds (uint16 timeout_period_mclks, uint8 vcsel_period_pclks)
{
    uint32 macro_period_ns = calc_macro_period(vcsel_period_pclks);

    return ((timeout_period_mclks * macro_period_ns) + (macro_period_ns / 2)) / 1000;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     将超时数值从 ms 转换到对应的 MCLKs
// 参数说明     timeout_period_us   超时周期 微秒单位
// 参数说明     vcsel_period_pclks  PCLK 值
// 返回参数     uint32              返回超时数值
// 使用示例     vl53l0x_timeout_microseconds_to_mclks(timeout_period_us, vcsel_period_pclks);
// 备注信息     将序列步骤超时从微秒转换为具有给定 VCSEL 周期的 MCLK (以 PCLK 为单位)
//-------------------------------------------------------------------------------------------------------------------
static uint32 vl53l0x_timeout_microseconds_to_mclks (uint32 timeout_period_us, uint8 vcsel_period_pclks)
{
    uint32 macro_period_ns = calc_macro_period(vcsel_period_pclks);

    return (((timeout_period_us * 1000) + (macro_period_ns / 2)) / macro_period_ns);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     对超时数值进行解码
// 参数说明     reg_val         超时时长 寄存器值
// 返回参数     uint16          返回超时数值
// 使用示例     vl53l0x_decode_timeout(reg_val);
// 备注信息     从寄存器值解码 MCLK 中的序列步骤超时
//-------------------------------------------------------------------------------------------------------------------
static uint16 vl53l0x_decode_timeout (uint16 reg_val)
{
  // 格式: (LSByte * 2 ^ MSByte) + 1
    return  (uint16)((reg_val & 0x00FF) <<
            (uint16)((reg_val & 0xFF00) >> 8)) + 1;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     对超时数值进行编码
// 参数说明     timeout_mclks   超时时长 -MCLKs 值
// 返回参数     uint16          返回编码值
// 使用示例     vl53l0x_encode_timeout(timeout_mclks);
// 备注信息     在 MCLK 中对超时的序列步骤超时寄存器值进行编码
//-------------------------------------------------------------------------------------------------------------------
static uint16 vl53l0x_encode_timeout (uint16 timeout_mclks)
{
    uint32 ls_byte = 0;
    uint16 ms_byte = 0;
    uint16 return_data = 0;

    if(0 < timeout_mclks)
    {
        // 格式: (LSByte * 2 ^ MSByte) + 1
        ls_byte = timeout_mclks - 1;
        while(0 < (ls_byte & 0xFFFFFF00))
        {
            ls_byte >>= 1;
            ms_byte++;
        }
        return_data = (ms_byte << 8) | ((uint16)ls_byte & 0xFF);
    }
    return return_data;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     获取序列步骤使能设置
// 参数说明     enables         序列使能步骤结构体
// 返回参数     void
// 使用示例     vl53l0x_get_sequence_step_enables(enables);
// 备注信息
//-------------------------------------------------------------------------------------------------------------------
static void vl53l0x_get_sequence_step_enables(vl53l0x_sequence_enables_step_struct *enables)
{
    uint8 sequence_config = 0;
    vl53l0x_read_registers(VL53L0X_SYSTEM_SEQUENCE_CONFIG, &sequence_config, 1);

    enables->tcc          = (sequence_config >> 4) & 0x1;
    enables->dss          = (sequence_config >> 3) & 0x1;
    enables->msrc         = (sequence_config >> 2) & 0x1;
    enables->pre_range    = (sequence_config >> 6) & 0x1;
    enables->final_range  = (sequence_config >> 7) & 0x1;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     获取脉冲周期
// 参数说明     type            预量程类型
// 返回参数     uint8           返回的周期值
// 使用示例     vl53l0x_get_vcsel_pulse_period(VL53L0X_VCSEL_PERIOD_PER_RANGE);
// 备注信息     在 PCLKs 中获取给定周期类型的 VCSEL 脉冲周期
//-------------------------------------------------------------------------------------------------------------------
static uint8 vl53l0x_get_vcsel_pulse_period (vl53l0x_vcsel_period_type_enum type)
{
    uint8 data_buffer = 0;
    if(VL53L0X_VCSEL_PERIOD_PER_RANGE == type)
    {
        vl53l0x_read_registers(VL53L0X_PRE_RANGE_CONFIG_VCSEL_PERIOD, &data_buffer, 1);
        data_buffer = decode_vcsel_period(data_buffer);
    }
    else if(VL53L0X_VCSEL_PERIOD_FINAL_RANGE == type)
    {
        vl53l0x_read_registers(VL53L0X_FINAL_RANGE_CONFIG_VCSEL_PERIOD, &data_buffer, 1);
        data_buffer = decode_vcsel_period(data_buffer);
    }
    else
    {
        data_buffer = 255;
    }
    return data_buffer;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     获取序列步骤超时设置
// 参数说明     enables         序列使能步骤结构体
// 参数说明     timeouts        序列超时步骤结构体
// 返回参数     void
// 使用示例     vl53l0x_get_sequence_step_timeouts(enables, timeouts);
// 备注信息     获取所有超时而不仅仅是请求的超时 并且还存储中间值
//-------------------------------------------------------------------------------------------------------------------
static void vl53l0x_get_sequence_step_timeouts (vl53l0x_sequence_enables_step_struct const *enables, vl53l0x_sequence_timeout_step_struct *timeouts)
{
    uint8 reg_buffer[2];
    uint16 reg16_buffer = 0;

    timeouts->pre_range_vcsel_period_pclks = vl53l0x_get_vcsel_pulse_period(VL53L0X_VCSEL_PERIOD_PER_RANGE);

    vl53l0x_read_registers(VL53L0X_MSRC_CONFIG_TIMEOUT_MACROP, reg_buffer, 1);
    timeouts->msrc_dss_tcc_mclks = reg_buffer[0] + 1;
    timeouts->msrc_dss_tcc_us = vl53l0x_timeout_mclks_to_microseconds(timeouts->msrc_dss_tcc_mclks, (uint8)timeouts->pre_range_vcsel_period_pclks);

    vl53l0x_read_registers(VL53L0X_PRE_RANGE_CONFIG_TIMEOUT_MACROP_HI, reg_buffer, 2);
    reg16_buffer = ((uint16) reg_buffer[0] << 8) | reg_buffer[1];
    timeouts->pre_range_mclks = vl53l0x_decode_timeout(reg16_buffer);
    timeouts->pre_range_us = vl53l0x_timeout_mclks_to_microseconds(timeouts->pre_range_mclks, (uint8)timeouts->pre_range_vcsel_period_pclks);

    timeouts->final_range_vcsel_period_pclks = vl53l0x_get_vcsel_pulse_period(VL53L0X_VCSEL_PERIOD_FINAL_RANGE);

    vl53l0x_read_registers(VL53L0X_FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI, reg_buffer, 2);
    reg16_buffer = ((uint16) reg_buffer[0] << 8) | reg_buffer[1];
    timeouts->final_range_mclks = vl53l0x_decode_timeout(reg16_buffer);

    if(enables->pre_range)
    {
        timeouts->final_range_mclks -= timeouts->pre_range_mclks;
    }

    timeouts->final_range_us = vl53l0x_timeout_mclks_to_microseconds(timeouts->final_range_mclks, (uint8)timeouts->final_range_vcsel_period_pclks);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     执行单次参考校准
// 参数说明     vhv_init_byte   预设校准值
// 返回参数     uint8           操作是否成功 0-成功 1-失败
// 使用示例     vl53l0x_get_vcsel_pulse_period(VL53L0X_VCSEL_PERIOD_PER_RANGE);
// 备注信息     在 PCLKs 中获取给定周期类型的 VCSEL 脉冲周期
//-------------------------------------------------------------------------------------------------------------------
static uint8 vl53l0x_perform_single_ref_calibration (uint8 vhv_init_byte)
{
    uint8 return_state = 0;
    uint8 data_buffer = 0;
    volatile uint16 loop_count = 0;
    do
    {
        vl53l0x_write_register(VL53L0X_SYSRANGE_START, 0x01 | vhv_init_byte);
        vl53l0x_read_registers(VL53L0X_MSRC_CONFIG_TIMEOUT_MACROP, &data_buffer, 1);
        while(0 == (data_buffer & 0x07))
        {
            system_delay_ms(1);
            vl53l0x_read_registers(VL53L0X_MSRC_CONFIG_TIMEOUT_MACROP, &data_buffer, 1);
            if(VL53L0X_TIMEOUT_COUNT < loop_count ++)
            {
                return_state = 1;
                break;
            }
        }
        if(return_state)
        {
            break;
        }
        vl53l0x_write_register(VL53L0X_SYSTEM_INTERRUPT_CLEAR, 0x01);
        vl53l0x_write_register(VL53L0X_SYSRANGE_START, 0x00);
    }while(0);

    return return_state;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     设置测量定时预算 (以微秒为单位)
// 参数说明     budget_us       设定的测量允许的时间
// 返回参数     uint8           操作结果 0-成功 1-失败
// 使用示例     vl53l0x_set_measurement_timing_budget(measurement_timing_budget_us);
// 备注信息     这是一次测量允许的时间
//              即在测距序列的子步骤之间分配时间预算
//              更长的时间预算允许更精确的测量
//              增加一个N倍的预算可以减少一个sqrt(N)倍的范围测量标准偏差
//              默认为33毫秒 最小值为20 ms
//-------------------------------------------------------------------------------------------------------------------
static uint8 vl53l0x_set_measurement_timing_budget (uint32 budget_us)
{
    uint8 return_state = 0;
    uint8 data_buffer[3];
    uint16 data = 0;

    vl53l0x_sequence_enables_step_struct enables;
    vl53l0x_sequence_timeout_step_struct timeouts;

    do
    {
        if(VL53L0X_MIN_TIMING_BUDGET > budget_us)
        {
            return_state = 1;
            break;
        }

        uint32 used_budget_us = VL53L0X_SET_START_OVERHEAD + VL53L0X_END_OVERHEAD;
        vl53l0x_get_sequence_step_enables(&enables);
        vl53l0x_get_sequence_step_timeouts(&enables, &timeouts);

        if (enables.tcc)
        {
            used_budget_us += (timeouts.msrc_dss_tcc_us + VL53L0X_TCC_OVERHEAD);
        }

        if (enables.dss)
        {
            used_budget_us += 2 * (timeouts.msrc_dss_tcc_us + VL53L0X_DSS_OVERHEAD);
        }
        else if (enables.msrc)
        {
            used_budget_us += (timeouts.msrc_dss_tcc_us + VL53L0X_MSRC_OVERHEAD);
        }

        if (enables.pre_range)
        {
            used_budget_us += (timeouts.pre_range_us + VL53L0X_PRERANGE_OVERHEAD);
        }

        if (enables.final_range)
        {
            // 请注意 最终范围超时由计时预算和序列中所有其他超时的总和决定
            // 如果没有空间用于最终范围超时 则将设置错误
            // 否则 剩余时间将应用于最终范围
            used_budget_us += VL53L0X_FINAL_RANGE_OVERHEAD;
            if (used_budget_us > budget_us)
            {
                // 请求的超时太大
                return_state = 1;
                break;
            }

            // 对于最终超时范围 必须添加预量程范围超时
            // 为此 最终超时和预量程超时必须以宏周期 MClks 表示
            // 因为它们具有不同的 VCSEL 周期
            uint32 final_range_timeout_us = budget_us - used_budget_us;
            uint16 final_range_timeout_mclks =
            (uint16)vl53l0x_timeout_microseconds_to_mclks(final_range_timeout_us,
                     (uint8)timeouts.final_range_vcsel_period_pclks);

            if (enables.pre_range)
            {
                final_range_timeout_mclks += timeouts.pre_range_mclks;
            }

            data = vl53l0x_encode_timeout(final_range_timeout_mclks);
            data_buffer[0] = VL53L0X_FINAL_RANGE_CONFIG_TIMEOUT_MACROP_HI;
            data_buffer[1] = ((data >> 8) & 0xFF);
            data_buffer[2] = (data & 0xFF);
            vl53l0x_write_array(data_buffer, 3);
        }
    }while(0);
    return return_state;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     获取测量定时预算 (以微秒为单位)
// 参数说明     void
// 返回参数     uint32          已设定的测量允许的时间
// 使用示例     vl53l0x_get_measurement_timing_budget();
// 备注信息
//-------------------------------------------------------------------------------------------------------------------
static uint32 vl53l0x_get_measurement_timing_budget (void)
{
    vl53l0x_sequence_enables_step_struct enables;
    vl53l0x_sequence_timeout_step_struct timeouts;

    // 开始和结束开销时间始终存在
    uint32 budget_us = VL53L0X_GET_START_OVERHEAD + VL53L0X_END_OVERHEAD;

    vl53l0x_get_sequence_step_enables(&enables);
    vl53l0x_get_sequence_step_timeouts(&enables, &timeouts);

    if (enables.tcc)
    {
        budget_us += (timeouts.msrc_dss_tcc_us + VL53L0X_TCC_OVERHEAD);
    }

    if (enables.dss)
    {
        budget_us += 2 * (timeouts.msrc_dss_tcc_us + VL53L0X_DSS_OVERHEAD);
    }
    else if (enables.msrc)
    {
        budget_us += (timeouts.msrc_dss_tcc_us + VL53L0X_MSRC_OVERHEAD);
    }

    if (enables.pre_range)
    {
        budget_us += (timeouts.pre_range_us + VL53L0X_PRERANGE_OVERHEAD);
    }

    if (enables.final_range)
    {
        budget_us += (timeouts.final_range_us + VL53L0X_FINAL_RANGE_OVERHEAD);
    }

    return budget_us;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     设置返回信号速率限制 该值单位为 MCPS (百万次每秒)
// 参数说明     limit_mcps      设置的最小速率
// 返回参数     void
// 使用示例     vl53l0x_set_signal_rate_limit(0.25);
// 备注信息     这个速率表示从目标反射并被设备检测到的信号的振幅
//              设置此限制可以确定传感器报告有效读数所需的最小测量值
//              设置一个较低的限制可以增加传感器的测量范围
//              但似乎也增加了 <由于来自目标以外的物体的不需要的反射导致> 得到不准确读数的可能性
//              默认为 0.25 MCPS 可预设范围为 0 - 511.99
//-------------------------------------------------------------------------------------------------------------------
static void vl53l0x_set_signal_rate_limit (float limit_mcps)
{
    zf_assert(limit_mcps >= 0 || limit_mcps <= 511.99);
    uint8 data_buffer[3];
    uint16 limit_mcps_16bit = (uint16)(limit_mcps * (1 << 7));

    data_buffer[0] = VL53L0X_FINAL_RANGE_CONFIG_MIN_COUNT_RATE_RTN_LIMIT;
    data_buffer[1] = ((limit_mcps_16bit >> 8) & 0xFF);
    data_buffer[2] = (limit_mcps_16bit & 0xFF);

    vl53l0x_write_array(data_buffer, 3);
}

static device_handle_t *s_vl53l0x_active = NULL;

static uint8 vl53l0x_update_measurement(vl53l0x_obj_t *sensor)
{
    uint8 reg_databuffer[3];

    if (NULL == sensor)
    {
        return VL53L0X_STATUS_HW_ERROR;
    }

    sensor->status = VL53L0X_STATUS_NOT_READY;

    vl53l0x_read_registers(VL53L0X_RESULT_INTERRUPT_STATUS, reg_databuffer, 1);
    if ((reg_databuffer[0] & 0x07) != 0)
    {
        vl53l0x_read_registers(VL53L0X_RESULT_RANGE_STATUS + 10, reg_databuffer, 2);
        sensor->dis = ((uint16)reg_databuffer[0] << 8) | reg_databuffer[1];
        sensor->status = VL53L0X_STATUS_VALID;
        sensor->updated = 1U;  // 标记数据已更新
        vl53l0x_write_register(VL53L0X_SYSTEM_INTERRUPT_CLEAR, 0x01);
        return sensor->status;
    }

    if (reg_databuffer[0] & 0x10)
    {
        vl53l0x_read_registers(VL53L0X_RESULT_RANGE_STATUS + 10, reg_databuffer, 2);
        vl53l0x_write_register(VL53L0X_SYSTEM_INTERRUPT_CLEAR, 0x01);
    }

    return sensor->status;
}

void vl53l0x_int_handler(void)
{
#if VL53L0X_INT_ENABLE
    vl53l0x_obj_t *sensor = NULL;

    if ((NULL != s_vl53l0x_active) && (NULL != s_vl53l0x_active->device))
    {
        sensor = (vl53l0x_obj_t *)s_vl53l0x_active->device;
        (void)vl53l0x_update_measurement(sensor);
    }
#endif
}

vl53l0x_obj_t vl53l0x_init(gpio_pin_enum scl_pin,
                           gpio_pin_enum sda_pin,
                           gpio_pin_enum xshut_pin)
{
    uint32 measurement_timing_budget_us;
    uint8 stop_variable = 0;
    uint8 return_state = 0;
    uint8 reg_data_buffer = 0;
    uint8 ref_spad_map[6];
    uint8 data_buffer[7];
    uint8 i = 0;
    vl53l0x_obj_t sensor = {0};

    sensor.scl_pin = scl_pin;
    sensor.sda_pin = sda_pin;
    sensor.xshut_pin = xshut_pin;

    memset(ref_spad_map, 0, sizeof(ref_spad_map));
    memset(data_buffer, 0, sizeof(data_buffer));

    soft_iic_init(&vl53l0x_iic_struct,
                  VL53L0X_DEV_ADDR,
                  VL53L0X_SOFT_IIC_DELAY,
                  sensor.scl_pin,
                  sensor.sda_pin);
    gpio_init(sensor.xshut_pin, GPO, GPIO_HIGH, GPO_PUSH_PULL);

    do
    {
        system_delay_ms(100);
        gpio_low(sensor.xshut_pin);
        system_delay_ms(50);
        gpio_high(sensor.xshut_pin);
        system_delay_ms(100);

        reg_data_buffer = vl53l0x_read_register(VL53L0X_IO_VOLTAGE_CONFIG);
        vl53l0x_write_register(VL53L0X_IO_VOLTAGE_CONFIG, reg_data_buffer | 0x01);

        vl53l0x_write_register(0x88, 0x00);

        vl53l0x_write_register(0x80, 0x01);
        vl53l0x_write_register(0xFF, 0x01);
        vl53l0x_write_register(0x00, 0x00);

        vl53l0x_read_registers(0x91, &stop_variable, 1);

        vl53l0x_write_register(0x00, 0x01);
        vl53l0x_write_register(0xFF, 0x00);
        vl53l0x_write_register(0x80, 0x00);

        reg_data_buffer = vl53l0x_read_register(VL53L0X_MSRC_CONFIG);
        vl53l0x_write_register(VL53L0X_MSRC_CONFIG, reg_data_buffer | 0x12);

        vl53l0x_set_signal_rate_limit(VL53L0X_DEFAULT_RATE_LIMIT);
        vl53l0x_write_register(VL53L0X_SYSTEM_SEQUENCE_CONFIG, 0xFF);

        if (vl53l0x_get_spad_info(&data_buffer[0], &data_buffer[1]))
        {
            return_state = 1;
            zf_log(0, "VL53L0X self check error.");
            break;
        }

        vl53l0x_read_registers(VL53L0X_GLOBAL_CONFIG_SPAD_ENABLES_REF_0, ref_spad_map, 6);

        vl53l0x_write_register(0xFF, 0x01);
        vl53l0x_write_register(VL53L0X_DYNAMIC_SPAD_REF_EN_START_OFFSET, 0x00);
        vl53l0x_write_register(VL53L0X_DYNAMIC_SPAD_NUM_REQUESTED_REF_SPAD, 0x2C);
        vl53l0x_write_register(0xFF, 0x00);
        vl53l0x_write_register(VL53L0X_GLOBAL_CONFIG_REF_EN_START_SELECT, 0xB4);

        data_buffer[2] = data_buffer[1] ? 12 : 0;
        for (i = 0; i < 48; i++)
        {
            if (i < data_buffer[2] || data_buffer[3] == data_buffer[0])
            {
                ref_spad_map[i / 8] &= ~(1 << (i % 8));
            }
            else if ((ref_spad_map[i / 8] >> (i % 8)) & 0x1)
            {
                data_buffer[3]++;
            }
        }

        data_buffer[0] = VL53L0X_GLOBAL_CONFIG_SPAD_ENABLES_REF_0;
        for (i = 1; i < 7; i++)
        {
            data_buffer[i] = ref_spad_map[i - 1];
        }
        vl53l0x_write_array(data_buffer, 7);

        vl53l0x_write_register(0xFF, 0x01);
        vl53l0x_write_register(0x00, 0x00);
        vl53l0x_write_register(0xFF, 0x00);
        vl53l0x_write_register(0x09, 0x00);
        vl53l0x_write_register(0x10, 0x00);
        vl53l0x_write_register(0x11, 0x00);
        vl53l0x_write_register(0x24, 0x01);
        vl53l0x_write_register(0x25, 0xFF);
        vl53l0x_write_register(0x75, 0x00);
        vl53l0x_write_register(0xFF, 0x01);
        vl53l0x_write_register(0x4E, 0x2C);
        vl53l0x_write_register(0x48, 0x00);
        vl53l0x_write_register(0x30, 0x20);
        vl53l0x_write_register(0xFF, 0x00);
        vl53l0x_write_register(0x30, 0x09);
        vl53l0x_write_register(0x54, 0x00);
        vl53l0x_write_register(0x31, 0x04);
        vl53l0x_write_register(0x32, 0x03);
        vl53l0x_write_register(0x40, 0x83);
        vl53l0x_write_register(0x46, 0x25);
        vl53l0x_write_register(0x60, 0x00);
        vl53l0x_write_register(0x27, 0x00);
        vl53l0x_write_register(0x50, 0x06);
        vl53l0x_write_register(0x51, 0x00);
        vl53l0x_write_register(0x52, 0x96);
        vl53l0x_write_register(0x56, 0x08);
        vl53l0x_write_register(0x57, 0x30);
        vl53l0x_write_register(0x61, 0x00);
        vl53l0x_write_register(0x62, 0x00);
        vl53l0x_write_register(0x64, 0x00);
        vl53l0x_write_register(0x65, 0x00);
        vl53l0x_write_register(0x66, 0xA0);
        vl53l0x_write_register(0xFF, 0x01);
        vl53l0x_write_register(0x22, 0x32);
        vl53l0x_write_register(0x47, 0x14);
        vl53l0x_write_register(0x49, 0xFF);
        vl53l0x_write_register(0x4A, 0x00);
        vl53l0x_write_register(0xFF, 0x00);
        vl53l0x_write_register(0x7A, 0x0A);
        vl53l0x_write_register(0x7B, 0x00);
        vl53l0x_write_register(0x78, 0x21);
        vl53l0x_write_register(0xFF, 0x01);
        vl53l0x_write_register(0x23, 0x34);
        vl53l0x_write_register(0x42, 0x00);
        vl53l0x_write_register(0x44, 0xFF);
        vl53l0x_write_register(0x45, 0x26);
        vl53l0x_write_register(0x46, 0x05);
        vl53l0x_write_register(0x40, 0x40);
        vl53l0x_write_register(0x0E, 0x06);
        vl53l0x_write_register(0x20, 0x1A);
        vl53l0x_write_register(0x43, 0x40);
        vl53l0x_write_register(0xFF, 0x00);
        vl53l0x_write_register(0x34, 0x03);
        vl53l0x_write_register(0x35, 0x44);
        vl53l0x_write_register(0xFF, 0x01);
        vl53l0x_write_register(0x31, 0x04);
        vl53l0x_write_register(0x4B, 0x09);
        vl53l0x_write_register(0x4C, 0x05);
        vl53l0x_write_register(0x4D, 0x04);
        vl53l0x_write_register(0xFF, 0x00);
        vl53l0x_write_register(0x44, 0x00);
        vl53l0x_write_register(0x45, 0x20);
        vl53l0x_write_register(0x47, 0x08);
        vl53l0x_write_register(0x48, 0x28);
        vl53l0x_write_register(0x67, 0x00);
        vl53l0x_write_register(0x70, 0x04);
        vl53l0x_write_register(0x71, 0x01);
        vl53l0x_write_register(0x72, 0xFE);
        vl53l0x_write_register(0x76, 0x00);
        vl53l0x_write_register(0x77, 0x00);
        vl53l0x_write_register(0xFF, 0x01);
        vl53l0x_write_register(0x0D, 0x01);
        vl53l0x_write_register(0xFF, 0x00);
        vl53l0x_write_register(0x80, 0x01);
        vl53l0x_write_register(0x01, 0xF8);
        vl53l0x_write_register(0xFF, 0x01);
        vl53l0x_write_register(0x8E, 0x01);
        vl53l0x_write_register(0x00, 0x01);
        vl53l0x_write_register(0xFF, 0x00);
        vl53l0x_write_register(0x80, 0x00);

        vl53l0x_write_register(VL53L0X_SYSTEM_INTERRUPT_GPIO_CONFIG, 0x04);
        reg_data_buffer = vl53l0x_read_register(VL53L0X_GPIO_HV_MUX_ACTIVE_HIGH);
        vl53l0x_write_register(VL53L0X_GPIO_HV_MUX_ACTIVE_HIGH, reg_data_buffer & ~0x10);
        vl53l0x_write_register(VL53L0X_SYSTEM_INTERRUPT_CLEAR, 0x01);

        measurement_timing_budget_us = vl53l0x_get_measurement_timing_budget();
        vl53l0x_write_register(VL53L0X_SYSTEM_SEQUENCE_CONFIG, 0xE8);
        vl53l0x_set_measurement_timing_budget(measurement_timing_budget_us);

        vl53l0x_write_register(VL53L0X_SYSTEM_SEQUENCE_CONFIG, 0x01);
        if (vl53l0x_perform_single_ref_calibration(0x40))
        {
            return_state = 1;
            zf_log(0, "VL53L0X reference calibration error.");
            break;
        }

        vl53l0x_write_register(VL53L0X_SYSTEM_SEQUENCE_CONFIG, 0x02);
        if (vl53l0x_perform_single_ref_calibration(0x00))
        {
            return_state = 1;
            zf_log(0, "VL53L0X reference calibration error.");
            break;
        }

        vl53l0x_write_register(VL53L0X_SYSTEM_SEQUENCE_CONFIG, 0xE8);
        system_delay_ms(100);

        vl53l0x_write_register(0x80, 0x01);
        vl53l0x_write_register(0xFF, 0x01);
        vl53l0x_write_register(0x00, 0x00);
        vl53l0x_write_register(0x91, stop_variable);
        vl53l0x_write_register(0x00, 0x01);
        vl53l0x_write_register(0xFF, 0x00);
        vl53l0x_write_register(0x80, 0x00);
        vl53l0x_write_register(VL53L0X_SYSRANGE_START, 0x02);
    } while (0);

#if VL53L0X_INT_ENABLE
    exti_init(VL53L0X_INT_PIN, EXTI_TRIGGER_FALLING);
#endif

    sensor.dis = 0U;
    sensor.status = (0U == return_state) ? VL53L0X_STATUS_NOT_READY : VL53L0X_STATUS_HW_ERROR;
    sensor.updated = 0U;
    return sensor;
}

void vl53l0x_update(device_handle_t *handle)
{
    vl53l0x_obj_t *sensor = NULL;

    if ((NULL == handle) || (NULL == handle->device) || (handle->type != DEVICE_VL53L0X))
    {
        return;
    }

    sensor = (vl53l0x_obj_t *)handle->device;
    if (VL53L0X_STATUS_HW_ERROR == sensor->status)
    {
        return;
    }

    s_vl53l0x_active = handle;
    (void)vl53l0x_update_measurement(sensor);
}

uint16 vl53l0x_read(device_handle_t *handle, uint8 *updated)
{
    vl53l0x_obj_t *sensor = NULL;

    if ((NULL == handle) || (NULL == handle->device) || (handle->type != DEVICE_VL53L0X))
    {
        if (NULL != updated)
        {
            *updated = 0U;
        }
        return 0U;
    }

    sensor = (vl53l0x_obj_t *)handle->device;
    s_vl53l0x_active = handle;

    if (NULL != updated)
    {
        *updated = sensor->updated;
        sensor->updated = 0U;  // 读取后清除标志
    }

    return sensor->dis;
}
