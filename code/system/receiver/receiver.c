/*********************************************************************************************************************
 * 文件名称          receiver
 * 设计说明          基于 comm_channel 面向对象接口实现底层硬件解耦
 ********************************************************************************************************************/

#include "receiver.h"
#include <stdio.h>
#include <string.h>
#include "rte.h"

//-------------------------------------------------------------------------------------------------------------------
// 内部暂存全局指针，提供给中断单字节回调使用（如果需要在真实中断里使用 receiver_byte_handler，它是没参数的）
//-------------------------------------------------------------------------------------------------------------------
static receiver_t *g_current_isr_receiver = NULL;


//-------------------------------------------------------------------------------------------------------------------
// 函数简介     计算校验和
//-------------------------------------------------------------------------------------------------------------------
static uint8 receiver_calculate_checksum(const uint8 *data, uint32 len)
{
    uint8 checksum = 0;
    for (uint32 i = 0; i < len; i++)
    {
        checksum ^= data[i];
    }
    return checksum;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     发送应答信号
//-------------------------------------------------------------------------------------------------------------------
static void receiver_send_ack(receiver_t *receiver, uint8 cmd, uint8 status)
{
    uint8 ack_packet[RECEIVER_ACK_PACKET_SIZE];

    ack_packet[0] = RECEIVER_ACK_HEADER_0;
    ack_packet[1] = RECEIVER_ACK_HEADER_1;
    ack_packet[2] = cmd;
    ack_packet[3] = status;
    ack_packet[4] = receiver_calculate_checksum(&ack_packet[2], 2);

    if (receiver && receiver->link) {
        data_link_send(receiver->link, ack_packet, RECEIVER_ACK_PACKET_SIZE);
    }
}

static float receiver_decode_float_le(const uint8 *bytes)
{
    float out;
    memcpy(&out, bytes, sizeof(float));
    return out;
}

static uint8 receiver_handle_sys_ctrl_cmd(const uint8 *payload, uint8 len)
{
    if (len != RECEIVER_SYS_PAYLOAD_LEN)
    {
        return RECEIVER_ACK_ERROR;
    }

    rte_sys_cmd_t sys_cmd;
    sys_cmd.motor_enabled = payload[0];
    rte_write_sys_cmd(&sys_cmd);
    
    printf("[SYS CMD] motor_enabled: %d\r\n", sys_cmd.motor_enabled);

    return RECEIVER_ACK_SUCCESS;
}

static uint8 receiver_handle_pid_tune_cmd(const uint8 *payload, uint8 len)
{
    if (len != RECEIVER_PID_PAYLOAD_LEN)
    {
        return RECEIVER_ACK_ERROR;
    }

    if (payload[0] >= RECEIVER_PID_COUNT)
    {
        return RECEIVER_ACK_ERROR;
    }

    rte_pid_tune_t tune;
    tune.id = (pid_id_e)payload[0];
    tune.p = receiver_decode_float_le(&payload[1]);
    tune.i = receiver_decode_float_le(&payload[5]);
    tune.d = receiver_decode_float_le(&payload[9]);
    
    tune.output_max = receiver_decode_float_le(&payload[13]);
    tune.integrate_max = receiver_decode_float_le(&payload[17]);
    tune.integrate_separation_err = receiver_decode_float_le(&payload[21]);
    tune.err_max = receiver_decode_float_le(&payload[25]);
    
    tune.output_limit_flag = payload[29];
    tune.integrate_limit_flag = payload[30];
    tune.integrate_separation_flag = payload[31];
    tune.err_limit_flag = payload[32];
    
    tune.polarity = receiver_decode_float_le(&payload[33]);

    rte_write_pid_tune(&tune);
    
    printf("[PID CMD] id: %d, p: %.3f, i: %.3f, d: %.3f\r\n", tune.id, tune.p, tune.i, tune.d);
    printf("          out_max: %.3f, int_max: %.3f, sep_err: %.3f, err_max: %.3f\r\n", 
           tune.output_max, tune.integrate_max, tune.integrate_separation_err, tune.err_max);
    printf("          flags:[out:%d, int:%d, sep:%d, err:%d], pol: %.3f\r\n",
           tune.output_limit_flag, tune.integrate_limit_flag, tune.integrate_separation_flag, tune.err_limit_flag, tune.polarity);

    return RECEIVER_ACK_SUCCESS;
}

static uint8 receiver_apply_frame(receiver_t *receiver)
{
    uint8 cmd = receiver->buffer[2];
    uint8 len = receiver->buffer[3];
    const uint8 *payload = &receiver->buffer[4];

    switch ((receiver_cmd_enum)cmd)
    {
    case RECEIVER_CMD_SYS_CTRL:
        return receiver_handle_sys_ctrl_cmd(payload, len);
    case RECEIVER_CMD_PID_TUNE:
        return receiver_handle_pid_tune_cmd(payload, len);
    default:
        break;
    }

    return RECEIVER_ACK_ERROR;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     多态接收层转接
// 必须兼容原本定义好的单字节回调函数类型
//-------------------------------------------------------------------------------------------------------------------
void receiver_byte_handler(uint8 byte) {
    if (!g_current_isr_receiver) return;
    
    receiver_t *recv = g_current_isr_receiver;

    switch (recv->state)
    {
    case RECEIVER_STATE_IDLE:
        if (byte == RECEIVER_PACKET_HEADER_0)
        {
            recv->buffer[0] = byte;
            recv->buffer_index = 1;
            recv->expected_len = 0;
            recv->state = RECEIVER_STATE_RECEIVING;
        }
        break;

    case RECEIVER_STATE_RECEIVING:
        if (recv->buffer_index >= RECEIVER_MAX_PACKET_SIZE)
        {
            recv->buffer_index = 0;
            recv->state = RECEIVER_STATE_ERROR;
            break;
        }

        recv->buffer[recv->buffer_index++] = byte;

        if (recv->buffer_index == 2)
        {
            if (recv->buffer[1] != RECEIVER_PACKET_HEADER_1)
            {
                recv->buffer_index = 0;
                recv->state = RECEIVER_STATE_IDLE;
            }
            break;
        }

        if (recv->buffer_index == 4)
        {
            recv->expected_len = recv->buffer[3];
            if (recv->expected_len > RECEIVER_MAX_PAYLOAD_LEN)
            {
                receiver_send_ack(recv, recv->buffer[2], RECEIVER_ACK_ERROR);
                recv->buffer_index = 0;
                recv->state = RECEIVER_STATE_ERROR;
            }
            break;
        }

        if (recv->buffer_index >= (uint32)(5 + recv->expected_len))
        {
            uint8 frame_checksum = recv->buffer[4 + recv->expected_len];
            uint8 calc_checksum = receiver_calculate_checksum(&recv->buffer[2], (uint32)(2 + recv->expected_len));
            uint8 cmd = recv->buffer[2];

            if (frame_checksum == calc_checksum)
            {
                uint8 status = receiver_apply_frame(recv);
                receiver_send_ack(recv, cmd, status);

                if (status == RECEIVER_ACK_SUCCESS)
                {
                    printf("\r\n[Receiver] cmd=0x%02X ok\r\n", cmd);
                    recv->state = RECEIVER_STATE_COMPLETE;
                }
                else
                {
                    recv->state = RECEIVER_STATE_ERROR;
                }
            }
            else
            {
                receiver_send_ack(recv, cmd, RECEIVER_ACK_ERROR);
                recv->state = RECEIVER_STATE_ERROR;
            }

            recv->buffer_index = 0;
            recv->expected_len = 0;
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
uint8 receiver_init(receiver_t *receiver, data_link_t *link)
{
    if (receiver == NULL) return 1;

    receiver->state = RECEIVER_STATE_IDLE;
    receiver->buffer_index = 0;
    receiver->expected_len = 0;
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
        receiver->expected_len = 0;
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     轮询任务，适用于像 SPI 这样没有接收中断，只能靠主循环去扒的接口
//-------------------------------------------------------------------------------------------------------------------
void receiver_poll_task(receiver_t *receiver)
{
    if (receiver == NULL || receiver->link == NULL) return;
    
    uint8 buffer[32]; // 每次拉取最多 32 字节
    uint32 read_len = data_link_read(receiver->link, buffer, sizeof(buffer));
    
    // 强制挂载到当前处理句柄以防止空指针异常
    g_current_isr_receiver = receiver;

    for (uint32 i = 0; i < read_len; i++)
    {
        receiver_byte_handler(buffer[i]);
    }
}
