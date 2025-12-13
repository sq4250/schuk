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
#ifndef _zf_device_icm42688_h_
#define _zf_device_icm42688_h_

#include "zf_common_typedef.h"

//====================================================硬件 SPI 驱动====================================================
#define ICM42688_SPI_SPEED          (10 * 1000 * 1000)                          // 硬件 SPI 速率
#define ICM42688_SPI                (SPI_0)                                     // 硬件 SPI 号
#define ICM42688_SPC_PIN            (SPI0_SCLK_P20_13)                          // 硬件 SPI SCK 引脚
#define ICM42688_SDI_PIN            (SPI0_MOSI_P20_14)                          // 硬件 SPI MOSI 引脚
#define ICM42688_SDO_PIN            (SPI0_MISO_P20_12)                          // 硬件 SPI MISO 引脚
//====================================================硬件 SPI 驱动====================================================

#define ICM42688_CS_PIN             (P20_10)                                     // CS 片选引脚
#define ICM42688_CS(x)              ((x) ? (gpio_high(ICM42688_CS_PIN)) : (gpio_low(ICM42688_CS_PIN)))

typedef enum
{
    ICM42688_AFS_2G,                                                             // 加速度计量程 ±2G  (ACC = Accelerometer 加速度计) (SGN = signum 带符号数 表示正负范围) (G = g 重力加速度 g≈9.80 m/s^2)
    ICM42688_AFS_4G,                                                             // 加速度计量程 ±4G
    ICM42688_AFS_8G,                                                             // 加速度计量程 ±8G
    ICM42688_AFS_16G,                                                            // 加速度计量程 ±16G
}icm42688_acc_sample_config;

typedef enum
{
    ICM42688_GFS_15_625DPS,                                                      // 陀螺仪量程 ±15.625DPS  (GYRO = Gyroscope 陀螺仪) (SGN = signum 带符号数 表示正负范围) (DPS = Degree Per Second 角速度单位 °/S)
    ICM42688_GFS_31_25DPS,                                                       // 陀螺仪量程 ±31.25DPS
    ICM42688_GFS_62_5DPS,                                                        // 陀螺仪量程 ±62.5DPS
    ICM42688_GFS_125DPS,                                                         // 陀螺仪量程 ±125DPS
    ICM42688_GFS_250DPS,                                                         // 陀螺仪量程 ±250DPS
    ICM42688_GFS_500DPS,                                                         // 陀螺仪量程 ±500DPS
    ICM42688_GFS_1000DPS,                                                        // 陀螺仪量程 ±1000DPS
    ICM42688_GFS_2000DPS,                                                        // 陀螺仪量程 ±2000DPS
}icm42688_gyro_sample_config;

typedef enum
{
    ICM42688_AODR_1_5625HZ,                                                      // 加速度计输出速率 1.5625Hz
    ICM42688_AODR_3_125HZ,                                                       // 加速度计输出速率 3.125Hz
    ICM42688_AODR_6_25HZ,                                                        // 加速度计输出速率 6.25Hz
    ICM42688_AODR_12_5HZ,                                                        // 加速度计输出速率 12.5Hz
    ICM42688_AODR_25HZ,                                                          // 加速度计输出速率 25Hz
    ICM42688_AODR_50HZ,                                                          // 加速度计输出速率 50Hz
    ICM42688_AODR_100HZ,                                                         // 加速度计输出速率 100Hz
    ICM42688_AODR_200HZ,                                                         // 加速度计输出速率 200Hz
    ICM42688_AODR_500HZ,                                                         // 加速度计输出速率 500Hz
    ICM42688_AODR_1000HZ,                                                        // 加速度计输出速率 1000Hz
    ICM42688_AODR_2000HZ,                                                        // 加速度计输出速率 2000Hz
    ICM42688_AODR_4000HZ,                                                        // 加速度计输出速率 4000Hz
    ICM42688_AODR_8000HZ,                                                        // 加速度计输出速率 8000Hz
    ICM42688_AODR_16000HZ,                                                       // 加速度计输出速率 16000Hz
    ICM42688_AODR_32000HZ,                                                       // 加速度计输出速率 32000Hz
}icm42688_acc_odr_config;

typedef enum
{
    ICM42688_GODR_X2HZ,                                                          // 陀螺仪输出速率 2Hz
    ICM42688_GODR_X1HZ,                                                          // 陀螺仪输出速率 1Hz
    ICM42688_GODR_X0HZ,                                                          // 陀螺仪输出速率 0Hz
    ICM42688_GODR_12_5HZ,                                                        // 陀螺仪输出速率 12.5Hz
    ICM42688_GODR_25HZ,                                                          // 陀螺仪输出速率 25Hz
    ICM42688_GODR_50HZ,                                                          // 陀螺仪输出速率 50Hz
    ICM42688_GODR_100HZ,                                                         // 陀螺仪输出速率 100Hz
    ICM42688_GODR_200HZ,                                                         // 陀螺仪输出速率 200Hz
    ICM42688_GODR_500HZ,                                                         // 陀螺仪输出速率 500Hz
    ICM42688_GODR_1000HZ,                                                        // 陀螺仪输出速率 1000Hz
    ICM42688_GODR_2000HZ,                                                        // 陀螺仪输出速率 2000Hz
    ICM42688_GODR_4000HZ,                                                        // 陀螺仪输出速率 4000Hz
    ICM42688_GODR_8000HZ,                                                        // 陀螺仪输出速率 8000Hz
    ICM42688_GODR_16000HZ,                                                       // 陀螺仪输出速率 16000Hz
    ICM42688_GODR_32000HZ,                                                       // 陀螺仪输出速率 32000Hz
}icm42688_gyro_odr_config;

// 兼容旧代码的枚举定义（保持原有枚举值名称和顺序）
enum icm42688_afs
{
    ICM42688_AFS_16G,                                                           // default
    ICM42688_AFS_8G,
    ICM42688_AFS_4G,
    ICM42688_AFS_2G,
};

enum icm42688_aodr
{
    ICM42688_AODR_32000HZ,
    ICM42688_AODR_16000HZ,
    ICM42688_AODR_8000HZ,
    ICM42688_AODR_4000HZ,
    ICM42688_AODR_2000HZ,
    ICM42688_AODR_1000HZ,                                                       // default
    ICM42688_AODR_200HZ,
    ICM42688_AODR_100HZ,
    ICM42688_AODR_50HZ,
    ICM42688_AODR_25HZ,
    ICM42688_AODR_12_5HZ,
    ICM42688_AODR_6_25HZ,
    ICM42688_AODR_3_125HZ,
    ICM42688_AODR_1_5625HZ,
    ICM42688_AODR_500HZ,
};

enum icm42688_gfs
{
    ICM42688_GFS_2000DPS,                                                       // default
    ICM42688_GFS_1000DPS,
    ICM42688_GFS_500DPS,
    ICM42688_GFS_250DPS,
    ICM42688_GFS_125DPS,
    ICM42688_GFS_62_5DPS,
    ICM42688_GFS_31_25DPS,
    ICM42688_GFS_15_625DPS,
};

enum icm42688_godr
{
    ICM42688_GODR_32000HZ,
    ICM42688_GODR_16000HZ,
    ICM42688_GODR_8000HZ,
    ICM42688_GODR_4000HZ,
    ICM42688_GODR_2000HZ,
    ICM42688_GODR_1000HZ,                                                       // default
    ICM42688_GODR_200HZ,
    ICM42688_GODR_100HZ,
    ICM42688_GODR_50HZ,
    ICM42688_GODR_25HZ,
    ICM42688_GODR_12_5HZ,
    ICM42688_GODR_X0HZ,
    ICM42688_GODR_X1HZ,
    ICM42688_GODR_X2HZ,
    ICM42688_GODR_500HZ,
};

//================================================定义 ICM42688 内部地址================================================
#define ICM42688_WHO_AM_I                   (0x75)                              // 设备ID寄存器
#define ICM42688_PWR_MGMT0                  (0x4E)                              // 电源管理寄存器0
#define ICM42688_ACCEL_CONFIG0              (0x50)                              // 加速度计配置寄存器0
#define ICM42688_GYRO_CONFIG0               (0x4F)                              // 陀螺仪配置寄存器0
#define ICM42688_ACCEL_DATA_X1              (0x1F)                              // 加速度计数据X高字节
#define ICM42688_ACCEL_DATA_X0              (0x20)                              // 加速度计数据X低字节
#define ICM42688_ACCEL_DATA_Y1              (0x21)                              // 加速度计数据Y高字节
#define ICM42688_ACCEL_DATA_Y0              (0x22)                              // 加速度计数据Y低字节
#define ICM42688_ACCEL_DATA_Z1              (0x23)                              // 加速度计数据Z高字节
#define ICM42688_ACCEL_DATA_Z0              (0x24)                              // 加速度计数据Z低字节
#define ICM42688_GYRO_DATA_X1               (0x25)                              // 陀螺仪数据X高字节
#define ICM42688_GYRO_DATA_X0               (0x26)                              // 陀螺仪数据X低字节
#define ICM42688_GYRO_DATA_Y1               (0x27)                              // 陀螺仪数据Y高字节
#define ICM42688_GYRO_DATA_Y0               (0x28)                              // 陀螺仪数据Y低字节
#define ICM42688_GYRO_DATA_Z1               (0x29)                              // 陀螺仪数据Z高字节
#define ICM42688_GYRO_DATA_Z0               (0x2A)                              // 陀螺仪数据Z低字节
//================================================定义 ICM42688 内部地址================================================

extern int16 icm42688_gyro_x, icm42688_gyro_y, icm42688_gyro_z;                 // 三轴陀螺仪数据      gyro (陀螺仪)
extern int16 icm42688_acc_x, icm42688_acc_y, icm42688_acc_z;                    // 三轴加速度计数据     acc (accelerometer 加速度计)
extern float icm42688_transition_factor[2];                                     // 转换实际值的比例

void  icm42688_get_acc              (void);                                     // 获取 ICM42688 加速度计数据
void  icm42688_get_gyro             (void);                                     // 获取 ICM42688 陀螺仪数据

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     将 ICM42688 加速度计数据转换为实际物理数据
// 参数说明     acc_value       任意轴的加速度计数据
// 返回参数     float           转换后的加速度值，单位为 g
// 使用示例     float data = icm42688_acc_transition(icm42688_acc_x);           // 单位为 g(m/s^2)
// 备注信息
//-------------------------------------------------------------------------------------------------------------------
#define icm42688_acc_transition(acc_value)      ((float)(acc_value) / icm42688_transition_factor[0])

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     将 ICM42688 陀螺仪数据转换为实际物理数据
// 参数说明     gyro_value      任意轴的陀螺仪数据
// 返回参数     float           转换后的角速度值，单位为 °/s
// 使用示例     float data = icm42688_gyro_transition(icm42688_gyro_x);         // 单位为 °/s
// 备注信息
//-------------------------------------------------------------------------------------------------------------------
#define icm42688_gyro_transition(gyro_value)    ((float)(gyro_value) / icm42688_transition_factor[1])

uint8 icm42688_init                 (void);                                     // 初始化 ICM42688

#ifdef __cplusplus
extern "C"
{
#endif

#ifdef __cplusplus
}
#endif

#endif
