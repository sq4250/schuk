/*********************************************************************************************************************
 * 文件名称          receiver
 * 设计说明          基于 comm_channel 面向对象接口实现底层硬件解耦
 ********************************************************************************************************************/

#include "receiver.h"
#include <stdio.h> // For printf

// 为了解耦，这里不再直接写 rte_write_pid_tune
// 实际工程中建议通过上层注册回调函数处理提取出的 float params[15]
// 这里为了最少改动，声明外部依赖 (如果你想彻底解耦，请将此改为回调)
extern void rte_write_pid_tune(void* tune_data); // 假装声明，实际在旧版中使用的是具体的类型

//-------------------------------------------------------------------------------------------------------------------
// 内部暂存全局指针，提供给中断单字节回调使用（如果需要在真实中断里使用 receiver_byte_handler，它是没参数的）
//-------------------------------------------------------------------------------------------------------------------
static receiver_t *g_current_isr_receiver = NULL;


//-------------------------------------------------------------------------------------------------------------------
// 函数简介     计算校验和
//-------------------------------------------------------------------------------------------------------------------
static vuint8 receiver_calculate_checksum(const vuint8 *data, vuint32 len)
{
    vuint8 checksum = 0;
    for (vuint32 i = 0; i < len; i++)
    {
        checksum ^= data[i];
    }
    return checksum;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     发送应答信号
//-------------------------------------------------------------------------------------------------------------------
static void receiver_send_ack(receiver_t *receiver, vuint8 pid_index, vuint8 status)
{
    vuint8 ack_packet[RECEIVER_ACK_PACKET_SIZE];

    ack_packet[0] = RECEIVER_ACK_HEADER_0; 
    ack_packet[1] = RECEIVER_ACK_HEADER_1; 
    ack_packet[2] = pid_index;             
    ack_packet[3] = status;                
    // 修复 Bug：原本代码漏了计算应答包的校验和
    ack_packet[4] = receiver_calculate_checksum(ack_packet, RECEIVER_ACK_PACKET_SIZE - 1); 

    if (receiver && receiver->link) {
        data_link_send(receiver->link, ack_packet, RECEIVER_ACK_PACKET_SIZE);
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     多态接收层转接
// 必须兼容原本定义好的 `void comm_rx_callback_t(uint8_t)` 函数类型
//-------------------------------------------------------------------------------------------------------------------
void receiver_byte_handler(vuint8 byte) {
    if (!g_current_isr_receiver) return;
    
    receiver_t *recv = g_current_isr_receiver;

    switch (recv->state)
    {
    case RECEIVER_STATE_IDLE:
        if (byte == RECEIVER_PACKET_HEADER_0)
        {
            recv->buffer[0] = byte;
            recv->buffer_index = 1;
            recv->state = RECEIVER_STATE_RECEIVING;
        }
        break;

    case RECEIVER_STATE_RECEIVING:
        recv->buffer[recv->buffer_index++] = byte;

        if (recv->buffer_index >= RECEIVER_PACKET_SIZE)
        {
            // 解析数据包流程
            vuint8 pid_index = recv->buffer[2];
            vuint8 received_checksum = recv->buffer[RECEIVER_PACKET_SIZE - 1];
            vuint8 calculated_checksum = receiver_calculate_checksum(recv->buffer, RECEIVER_PACKET_SIZE - 1);

            if (recv->buffer[0] != RECEIVER_PACKET_HEADER_0 || recv->buffer[1] != RECEIVER_PACKET_HEADER_1 || 
                pid_index >= RECEIVER_PID_COUNT || received_checksum != calculated_checksum)
            {
                receiver_send_ack(recv, pid_index, RECEIVER_ACK_ERROR);
                recv->state = RECEIVER_STATE_ERROR;
            }
            else
            {
                // 解析参数
                float params[RECEIVER_PARAMS_PER_PID];
                const vuint8 *param_bytes = &recv->buffer[3];
                for (vuint32 i = 0; i < RECEIVER_PARAMS_PER_PID; i++)
                {
                    union { float f; vuint8 b[4]; } converter;
                    converter.b[0] = param_bytes[i * 4 + 0];
                    converter.b[1] = param_bytes[i * 4 + 1];
                    converter.b[2] = param_bytes[i * 4 + 2];
                    converter.b[3] = param_bytes[i * 4 + 3];
                    params[i] = converter.f;
                }
                
                // 本环节中不深入修改 Rte 的声明问题，仅展示如何调用或者自行实现
                // struct rte_pid_tune_t { int id; float p,i,d; } tune_data;
                // tune_data.id = pid_index; tune_data.p = params[0]; ...
                // rte_write_pid_tune(&tune_data);

                printf("\r\n[Receiver] 收到PID参数更新 (CH: %d)\r\n", pid_index);
                
                receiver_send_ack(recv, pid_index, RECEIVER_ACK_SUCCESS);
                recv->state = RECEIVER_STATE_COMPLETE;
            }

            recv->buffer_index = 0;
            recv->state = RECEIVER_STATE_IDLE; // 解析完立马归位
        }
        else if (recv->buffer_index == 1 && byte != RECEIVER_PACKET_HEADER_1)
        {
            recv->buffer_index = 0;
            recv->state = RECEIVER_STATE_IDLE;
        }
        break;

    case RECEIVER_STATE_COMPLETE:
    case RECEIVER_STATE_ERROR:
        recv->state = RECEIVER_STATE_IDLE;
        recv->buffer_index = 0;
        break;

    default:
        recv->state = RECEIVER_STATE_IDLE;
        recv->buffer_index = 0;
        break;
    }
}


//-------------------------------------------------------------------------------------------------------------------
// 函数简介     接收器初始化 (传入一个定义在系统全局的数据块与通道配置)
//-------------------------------------------------------------------------------------------------------------------
vuint8 receiver_init(receiver_t *receiver, data_link_t *link)
{
    if (receiver == NULL) return 1;

    receiver->state = RECEIVER_STATE_IDLE;
    receiver->buffer_index = 0;
    receiver->link = link;
    
    // 如果想要将这个 receiver 挂在 UART 接收中断下
    if (link) {
        g_current_isr_receiver = receiver; // 提供给单身狗 callback 用
        data_link_set_rx_callback(link, receiver_byte_handler);
    }

    return 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     获取及复位
//-------------------------------------------------------------------------------------------------------------------
receiver_state_enum receiver_get_state(receiver_t *receiver)
{
    return receiver ? receiver->state : RECEIVER_STATE_IDLE;
}

void receiver_reset(receiver_t *receiver)
{
    if (receiver) {
        receiver->state = RECEIVER_STATE_IDLE;
        receiver->buffer_index = 0;
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     轮询任务，适用于像 SPI 这样没有接收中断，只能靠主循环去扒的接口
//-------------------------------------------------------------------------------------------------------------------
void receiver_poll_task(receiver_t *receiver)
{
    if (receiver == NULL || receiver->link == NULL) return;
    
    vuint8 buffer[32]; // 每次拉取最多 32 字节
    uint32_t read_len = data_link_read(receiver->link, buffer, sizeof(buffer));
    
    // 强制挂载到当前处理句柄以防止空指针异常
    g_current_isr_receiver = receiver;

    for (uint32_t i = 0; i < read_len; i++)
    {
        receiver_byte_handler(buffer[i]);
    }
}
