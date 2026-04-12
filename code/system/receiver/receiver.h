/*********************************************************************************************************************
* 文件名称          receiver
* 功能描述          接收模块，用于接收PID参数更新指令，或其它应用层数据解包
* 设计说明          基于 comm_channel 面向对象接口实现底层硬件解耦
********************************************************************************************************************/

#ifndef _SYSTEM_RECEIVER_H_
#define _SYSTEM_RECEIVER_H_

#include "zf_common_typedef.h"
#include "data_link.h" // 引入统一通信抽象层
#include "debug_log.h"

// 接收器状态枚举
typedef enum
{
    RECEIVER_STATE_IDLE,        // 空闲状态
    RECEIVER_STATE_RECEIVING,   // 接收中
    RECEIVER_STATE_COMPLETE,    // 接收完成
    RECEIVER_STATE_ERROR        // 接收错误
} receiver_state_enum;

// 数据包结构定义
#define RECEIVER_PACKET_HEADER_0     (0xAA)
#define RECEIVER_PACKET_HEADER_1     (0x55)
#define RECEIVER_ACK_HEADER_0        (0xBB)
#define RECEIVER_ACK_HEADER_1        (0x66)

#define RECEIVER_MAX_PAYLOAD_LEN     (64)
#define RECEIVER_MAX_PACKET_SIZE     (2 + 1 + 1 + RECEIVER_MAX_PAYLOAD_LEN + 1)

typedef enum
{
    RECEIVER_CMD_SYS_CTRL = 0x01, // payload: [motor_enable]
    RECEIVER_CMD_PID_TUNE = 0x10, // payload: [id, p, i, d, out_max, int_max, sep_err, err_max, 4x flags, loop_enabled, polarity, period] (42 bytes)
    RECEIVER_CMD_ATTITUDE_BIAS = 0x11, // payload: [roll_bias, pitch_bias, yaw_bias] (12 bytes)
    RECEIVER_CMD_HEIGHT = 0x12, // payload: [target_height] (4 bytes)
    RECEIVER_CMD_PILOT = 0x13, // payload: [hover_duty] (4 bytes)
    RECEIVER_CMD_CAR_COMM_CTRL = 0x14 // payload: [publish_enable]
} receiver_cmd_enum;

#define RECEIVER_PID_PAYLOAD_LEN     (42)
#define RECEIVER_PID_PAYLOAD_LEN_LEGACY (41)
#define RECEIVER_SYS_PAYLOAD_LEN     (1)
#define RECEIVER_ATTITUDE_BIAS_PAYLOAD_LEN (12)
#define RECEIVER_HEIGHT_PAYLOAD_LEN  (4)
#define RECEIVER_PILOT_PAYLOAD_LEN   (4)
#define RECEIVER_CAR_COMM_CTRL_PAYLOAD_LEN (1)
#define RECEIVER_PID_COUNT           (12)

// 应答状态定义
#define RECEIVER_ACK_SUCCESS         (0x00)
#define RECEIVER_ACK_ERROR           (0xFF)

#define RECEIVER_ACK_PACKET_SIZE     (5)
#define RECEIVER_MANAGER_MAX_INSTANCES (8)

// 面向对象的接收器句柄
typedef struct {
    uint8              buffer[RECEIVER_MAX_PACKET_SIZE];
    uint32             buffer_index;
    uint8              expected_len;
    receiver_state_enum state;
    data_link_t*        link; // 绑定的物理底层通信通道
} receiver_t;

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     接收器初始化 (依赖注入通信通道)
// 参数说明     receiver_t*     要初始化的接收器对象内存
// 参数说明     link            绑定的底层通信链路 (可以是 wifi_spi, bluetooth 等)
// 返回参数     uint8            0-成功 1-失败
//-------------------------------------------------------------------------------------------------------------------
uint8 receiver_init(receiver_t *receiver, data_link_t *link);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     后台服务：从绑定链路拉取数据并喂给接收器解析状态机
//-------------------------------------------------------------------------------------------------------------------
void receiver_service(receiver_t *receiver);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     兼容旧接口：等价于 receiver_service
//-------------------------------------------------------------------------------------------------------------------
void receiver_poll_task(receiver_t *receiver);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     多接收器管理接口：支持后台统一轮询多个独立链路
//-------------------------------------------------------------------------------------------------------------------
uint8 receiver_manager_register(receiver_t *receiver);
void receiver_manager_clear(void);
void receiver_service_all(void);

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     工具函数：获取接收器状态与重置
//-------------------------------------------------------------------------------------------------------------------
receiver_state_enum receiver_get_state(receiver_t *receiver);
void receiver_reset(receiver_t *receiver);

#endif // _SYSTEM_RECEIVER_H_


