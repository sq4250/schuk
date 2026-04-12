/*********************************************************************************************************************
* 文件名称          upper_comm
* 功能描述          上位机通信接收模块，用于接收参数更新指令及其它应用层数据
* 设计说明          基于 data_link 面向对象接口实现底层硬件解耦
********************************************************************************************************************/

#ifndef _SYSTEM_UPPER_COMM_H_
#define _SYSTEM_UPPER_COMM_H_

#include "zf_common_typedef.h"
#include "data_link.h"
#include "debug_log.h"

typedef enum
{
    UPPER_COMM_STATE_IDLE,
    UPPER_COMM_STATE_RECEIVING,
    UPPER_COMM_STATE_COMPLETE,
    UPPER_COMM_STATE_ERROR
} upper_comm_state_enum;

typedef enum
{
    UPPER_COMM_CMD_SYS_CTRL = 0x01,
    UPPER_COMM_CMD_PID_TUNE = 0x10,
    UPPER_COMM_CMD_ATTITUDE_BIAS = 0x11,
    UPPER_COMM_CMD_HEIGHT = 0x12,
    UPPER_COMM_CMD_PILOT = 0x13,
    UPPER_COMM_CMD_CAR_COMM_CTRL = 0x14
} upper_comm_cmd_enum;

#define UPPER_COMM_MAX_PAYLOAD_LEN             (64)
#define UPPER_COMM_MAX_PACKET_SIZE             (2 + 1 + 1 + UPPER_COMM_MAX_PAYLOAD_LEN + 1)
#define UPPER_COMM_PID_PAYLOAD_LEN             (42)
#define UPPER_COMM_PID_PAYLOAD_LEN_LEGACY      (41)
#define UPPER_COMM_SYS_PAYLOAD_LEN             (1)
#define UPPER_COMM_ATTITUDE_BIAS_PAYLOAD_LEN   (12)
#define UPPER_COMM_HEIGHT_PAYLOAD_LEN          (4)
#define UPPER_COMM_PILOT_PAYLOAD_LEN           (4)
#define UPPER_COMM_CAR_COMM_CTRL_PAYLOAD_LEN   (1)
#define UPPER_COMM_PID_COUNT                   (12)

#define UPPER_COMM_ACK_SUCCESS                 (0x00)
#define UPPER_COMM_ACK_ERROR                   (0xFF)

#define UPPER_COMM_MANAGER_MAX_INSTANCES       (8)

typedef struct
{
    uint8 buffer[UPPER_COMM_MAX_PACKET_SIZE];
    uint32 buffer_index;
    uint8 expected_len;
    upper_comm_state_enum state;
    data_link_t *link;
} upper_comm_t;

uint8 upper_comm_init(upper_comm_t *comm, data_link_t *link);
void upper_comm_service(upper_comm_t *comm);
void upper_comm_poll_task(upper_comm_t *comm);

uint8 upper_comm_manager_register(upper_comm_t *comm);
void upper_comm_manager_clear(void);
void upper_comm_service_all(void);

upper_comm_state_enum upper_comm_get_state(upper_comm_t *comm);
void upper_comm_reset(upper_comm_t *comm);

#endif
