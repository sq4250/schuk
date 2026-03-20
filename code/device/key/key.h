/*
* 文件名：key.h
* 作者：ZeroHzzzz
* 日期：2026-01-18
* 描述：按键设备驱动

*/

#ifndef _DEVICE_KEY_H_
#define _DEVICE_KEY_H_

#include "system/log/system_log.h"
#include "zf_driver_gpio.h"

//==================================================定义 按键 基本配置================================================
// 按键引脚由外部在 key_init() 传入
// 定义按键顺序对应下方 key_index_enum 枚举体中定义的顺序
// 如果用户新增按键 需要同步在下方 key_index_enum 枚举体中新增按键

#define KEY_RELEASE_LEVEL (GPIO_HIGH) // 按键的默认状态 也就是按键释放状态的电平
#define KEY_MAX_SHOCK_PERIOD (10)     // 按键消抖检测时长 单位毫秒 低于这个时长的信号会被认为是杂波抖动
#define KEY_LONG_PRESS_PERIOD (1000)  // 最小长按时长 单位毫秒 高于这个时长的信号会被认为是长按动作
#define KEY_FIFO_SIZE (20)            // 按键事件FIFO缓冲区大小
//==================================================定义 按键 基本配置================================================

//==================================================定义 按键 参数结构体===============================================
typedef enum
{
    KEY_1,
    KEY_2,
    KEY_3,
    KEY_4,
    KEY_5,
    KEY_NUMBER,
} key_index_enum; // 按键索引 对应上方定义的按键引脚个数 默认定义四个按键

typedef enum
{
    KEY_NONE = 0,    // 无按键事件
    KEY_SHORT_PRESS, // 按键短按状态
    KEY_LONG_PRESS,  // 按键长按状态
    KEY_RELEASE,     // 按键释放状态
} key_state_enum;
//==================================================定义 按键 参数结构体===============================================

//==================================================声明 按键 基础函数===============================================
void key_scanner(void);                                             // 按键状态扫描
key_state_enum key_get_state(key_index_enum key_idx);               // 获取按键状态(读取后自动清除) -- 推荐使用 key_check_event
uint8 key_check_event(key_index_enum *key, key_state_enum *state); // 从FIFO取出下一个按键事件(返回1表示有事件)
void key_init(uint32 period, const gpio_pin_enum pin_list[KEY_NUMBER]);  // 按键初始化(必须传入扫描周期和引脚列表)
//==================================================声明 按键 基础函数===============================================

#endif
