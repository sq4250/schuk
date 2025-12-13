/*********************************************************************************************************************
* TC264 Opensourec Library 即（TC264 开源库）是一个基于官方 SDK 接口的第三方开源库
* Copyright (c) 2022 SEEKFREE 逐飞科技
*
* 本文件是 TC264 开源库的一部分
*
* TC264 开源库 是免费软件
* 您可以根据自由软件基金会发布的 GPL（GNU General Public License，即 GNU通用公共许可证）的条款
* 即 GPL 的第3版（即 GPL3.0）或（您选择的）任何后来的版本，重新发布和/或修改它
*
* 本开源库的发布是希望它能发挥作用，但并未对其作任何的保证
* 甚至没有隐含的适销性或适合特定用途的保证
* 更多细节请参见 GPL
*
* 您应该在收到本开源库的同时收到一份 GPL 的副本
* 如果没有，请参阅<https://www.gnu.org/licenses/>
*
* 额外注明：
* 本开源库使用 GPL3.0 开源许可证协议 以上许可申明为译文版本
* 许可申明英文版在 libraries/doc 文件夹下的 GPL3_permission_statement.txt 文件中
* 许可证副本在 libraries 文件夹下 即该文件夹下的 LICENSE 文件
* 欢迎各位使用并传播本程序 但修改内容时必须保留逐飞科技的版权声明（即本声明）
*
* 文件名称          icm42688
* 公司名称          成都逐飞科技有限公司
* 版本信息          查看 libraries/doc 文件夹内 version 文件 版本说明
* 开发环境          ADS v1.10.2
* 适用平台          TC264D
* 店铺链接          https://seekfree.taobao.com/
*
* 修改记录
* 日期              作者                备注
* 2025-01-XX       Auto               参考其他IMU驱动重写
********************************************************************************************************************/
/*********************************************************************************************************************
* 接线定义：
*                   ------------------------------------
*                   模块管脚            单片机管脚
*                   // 硬件 SPI 引脚
*                   SCL/SPC           查看 icm42688.h 中 ICM42688_SPC_PIN 宏定义
*                   SDA/DSI           查看 icm42688.h 中 ICM42688_SDI_PIN 宏定义
*                   SA0/SDO           查看 icm42688.h 中 ICM42688_SDO_PIN 宏定义
*                   CS                查看 icm42688.h 中 ICM42688_CS_PIN 宏定义
*                   VCC               3.3V电源
*                   GND               电源地
*                   其余引脚悬空
*                   ------------------------------------
********************************************************************************************************************/

#include "zf_common_debug.h"
#include "zf_driver_delay.h"
#include "zf_driver_spi.h"
#include "zf_driver_gpio.h"
#include "icm42688.h"

int16 icm42688_gyro_x = 0, icm42688_gyro_y = 0, icm42688_gyro_z = 0;            // 三轴陀螺仪数据      gyro (陀螺仪)
int16 icm42688_acc_x = 0, icm42688_acc_y = 0, icm42688_acc_z = 0;               // 三轴加速度计数据    acc (accelerometer 加速度计)
float icm42688_transition_factor[2] = {32768.0f, 32768.0f};                      // 转换实际值的比例

#define ICM42688_TIMEOUT_COUNT      (0x00FF)                                     // ICM42688 超时计数
#define ICM42688_SPI_R              (0x80)                                       // SPI 读标志位

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     ICM42688 写寄存器
// 参数说明     reg             寄存器地址
// 参数说明     data            数据
// 返回参数     void
// 使用示例     icm42688_write_register(ICM42688_PWR_MGMT0, 0x00);
// 备注信息     内部调用
//-------------------------------------------------------------------------------------------------------------------
static void icm42688_write_register(uint8 reg, uint8 data)
{
    ICM42688_CS(0);
    spi_write_8bit_register(ICM42688_SPI, reg, data);
    ICM42688_CS(1);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     ICM42688 读寄存器
// 参数说明     reg             寄存器地址
// 返回参数     uint8           数据
// 使用示例     icm42688_read_register(ICM42688_WHO_AM_I);
// 备注信息     内部调用
//-------------------------------------------------------------------------------------------------------------------
static uint8 icm42688_read_register(uint8 reg)
{
    uint8 data = 0;
    ICM42688_CS(0);
    data = spi_read_8bit_register(ICM42688_SPI, reg | ICM42688_SPI_R);
    ICM42688_CS(1);
    return data;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     ICM42688 读数据
// 参数说明     reg             寄存器地址
// 参数说明     data            数据缓冲区
// 参数说明     len             数据长度
// 返回参数     void
// 使用示例     icm42688_read_registers(ICM42688_ACCEL_DATA_X1, dat, 6);
// 备注信息     内部调用
//-------------------------------------------------------------------------------------------------------------------
static void icm42688_read_registers(uint8 reg, uint8 *data, uint32 len)
{
    ICM42688_CS(0);
    spi_read_8bit_registers(ICM42688_SPI, reg | ICM42688_SPI_R, data, len);
    ICM42688_CS(1);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     ICM42688 自检
// 参数说明     void
// 返回参数     uint8           1-自检失败 0-自检成功
// 使用示例     icm42688_self_check();
// 备注信息     内部调用
//-------------------------------------------------------------------------------------------------------------------
static uint8 icm42688_self_check(void)
{
    uint8 dat = 0, return_state = 0;
    uint16 timeout_count = 0;

    while(0x47 != dat)                                                          // 判断 ID 是否正确 (ICM42688的WHO_AM_I值为0x47)
    {
        if(ICM42688_TIMEOUT_COUNT < timeout_count ++)
        {
            return_state = 1;
            break;
        }
        dat = icm42688_read_register(ICM42688_WHO_AM_I);
        system_delay_ms(10);
    }
    return return_state;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     获取 ICM42688 加速度计数据
// 参数说明     void
// 返回参数     void
// 使用示例     icm42688_get_acc();                                             // 执行该函数后，直接查看对应的变量即可
// 备注信息
//-------------------------------------------------------------------------------------------------------------------
void icm42688_get_acc(void)
{
    uint8 dat[6];

    icm42688_read_registers(ICM42688_ACCEL_DATA_X1, dat, 6);
    icm42688_acc_x = (int16)(((uint16)dat[0] << 8) | dat[1]);
    icm42688_acc_y = (int16)(((uint16)dat[2] << 8) | dat[3]);
    icm42688_acc_z = (int16)(((uint16)dat[4] << 8) | dat[5]);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     获取 ICM42688 陀螺仪数据
// 参数说明     void
// 返回参数     void
// 使用示例     icm42688_get_gyro();                                            // 执行该函数后，直接查看对应的变量即可
// 备注信息
//-------------------------------------------------------------------------------------------------------------------
void icm42688_get_gyro(void)
{
    uint8 dat[6];

    icm42688_read_registers(ICM42688_GYRO_DATA_X1, dat, 6);
    icm42688_gyro_x = (int16)(((uint16)dat[0] << 8) | dat[1]);
    icm42688_gyro_y = (int16)(((uint16)dat[2] << 8) | dat[3]);
    icm42688_gyro_z = (int16)(((uint16)dat[4] << 8) | dat[5]);
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     设置 ICM42688 加速度计和陀螺仪量程和输出速率
// 参数说明     afs             加速度计量程
// 参数说明     aodr            加速度计输出速率
// 参数说明     gfs             陀螺仪量程
// 参数说明     godr            陀螺仪输出速率
// 返回参数     uint8           1-设置失败 0-设置成功
// 使用示例     icm42688_set_range(ICM42688_AFS_16G, ICM42688_AODR_1000HZ, ICM42688_GFS_2000DPS, ICM42688_GODR_1000HZ);
// 备注信息     内部调用
//-------------------------------------------------------------------------------------------------------------------
static uint8 icm42688_set_range(enum icm42688_afs afs, enum icm42688_aodr aodr, enum icm42688_gfs gfs, enum icm42688_godr godr)
{
    uint8 return_state = 0;

    // 配置加速度计量程和输出速率
    icm42688_write_register(ICM42688_ACCEL_CONFIG0, (afs << 5) | (aodr + 1));

    // 配置陀螺仪量程和输出速率
    icm42688_write_register(ICM42688_GYRO_CONFIG0, (gfs << 5) | (godr + 1));

    // 设置加速度计转换因子
    switch(afs)
    {
        case ICM42688_AFS_2G:
            icm42688_transition_factor[0] = 16384.0f;                            // 加速度计量程为:±2g
            break;
        case ICM42688_AFS_4G:
            icm42688_transition_factor[0] = 8192.0f;                              // 加速度计量程为:±4g
            break;
        case ICM42688_AFS_8G:
            icm42688_transition_factor[0] = 4096.0f;                              // 加速度计量程为:±8g
            break;
        case ICM42688_AFS_16G:
            icm42688_transition_factor[0] = 2048.0f;                              // 加速度计量程为:±16g
            break;
        default:
            zf_log(0, "ICM42688_AFS set error.");
            return_state = 1;
            break;
    }

    // 设置陀螺仪转换因子
    switch(gfs)
    {
        case ICM42688_GFS_15_625DPS:
            icm42688_transition_factor[1] = 2097.152f;                           // 陀螺仪量程为:±15.625dps (32768/15.625)
            break;
        case ICM42688_GFS_31_25DPS:
            icm42688_transition_factor[1] = 1048.576f;                           // 陀螺仪量程为:±31.25dps (32768/31.25)
            break;
        case ICM42688_GFS_62_5DPS:
            icm42688_transition_factor[1] = 524.288f;                            // 陀螺仪量程为:±62.5dps (32768/62.5)
            break;
        case ICM42688_GFS_125DPS:
            icm42688_transition_factor[1] = 262.144f;                            // 陀螺仪量程为:±125dps (32768/125)
            break;
        case ICM42688_GFS_250DPS:
            icm42688_transition_factor[1] = 131.072f;                            // 陀螺仪量程为:±250dps (32768/250)
            break;
        case ICM42688_GFS_500DPS:
            icm42688_transition_factor[1] = 65.536f;                             // 陀螺仪量程为:±500dps (32768/500)
            break;
        case ICM42688_GFS_1000DPS:
            icm42688_transition_factor[1] = 32.768f;                             // 陀螺仪量程为:±1000dps (32768/1000)
            break;
        case ICM42688_GFS_2000DPS:
            icm42688_transition_factor[1] = 16.384f;                              // 陀螺仪量程为:±2000dps (32768/2000)
            break;
        default:
            zf_log(0, "ICM42688_GFS set error.");
            return_state = 1;
            break;
    }

    return return_state;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     初始化 ICM42688
// 参数说明     void
// 返回参数     uint8           1-初始化失败 0-初始化成功
// 使用示例     icm42688_init();
// 备注信息
//-------------------------------------------------------------------------------------------------------------------
uint8 icm42688_init(void)
{
    uint8 return_state = 0;

    system_delay_ms(20);                                                        // 等待设备上电成功

    // SPI初始化
    spi_init(ICM42688_SPI, SPI_MODE0, ICM42688_SPI_SPEED, ICM42688_SPC_PIN, ICM42688_SDI_PIN, ICM42688_SDO_PIN, SPI_CS_NULL);
    gpio_init(ICM42688_CS_PIN, GPO, GPIO_HIGH, GPO_PUSH_PULL);                // 配置 ICM42688 的CS端口

    do
    {
        // 自检
        if(icm42688_self_check())
        {
            // 如果程序在输出了断言信息 并且提示出错位置在这里
            // 那么就是 ICM42688 自检出错并超时退出了
            // 检查一下接线有没有问题 如果没问题可能就是坏了
            zf_log(0, "icm42688 self check error.");
            return_state = 1;
            break;
        }

        // 复位设备
        icm42688_write_register(ICM42688_PWR_MGMT0, 0x00);
        system_delay_ms(10);                                                    // 操作完PWR_MGMT0寄存器后200us内不能有任何读写寄存器的操作

        // 设置加速度计和陀螺仪的量程和输出速率
        if(icm42688_set_range(ICM42688_AFS_16G, ICM42688_AODR_1000HZ, ICM42688_GFS_2000DPS, ICM42688_GODR_1000HZ))
        {
            zf_log(0, "icm42688 set range error.");
            return_state = 1;
            break;
        }

        // 设置GYRO_MODE,ACCEL_MODE为低噪声模式
        icm42688_write_register(ICM42688_PWR_MGMT0, 0x0F);
        system_delay_ms(10);

    }while(0);

    return return_state;
}
