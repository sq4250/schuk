/*********************************************************************************************************************
 * 文件名称          receiver
 * 设计说明          基于 comm_channel 面向对象接口实现底层硬件解耦
 ********************************************************************************************************************/

#include "receiver.h"
#include <string.h>
#include "dispatcher.h"

static receiver_t *s_receivers[RECEIVER_MANAGER_MAX_INSTANCES];
static uint32 s_receiver_count = 0;

static uint8 receiver_calculate_checksum(const uint8 *data, uint32 len)
{
    uint8 checksum = 0;
    uint32 i;

    for (i = 0; i < len; i++)
    {
        checksum ^= data[i];
    }

    return checksum;
}

static void receiver_send_ack(receiver_t *receiver, uint8 cmd, uint8 status)
{
    uint8 ack_packet[RECEIVER_ACK_PACKET_SIZE];

    ack_packet[0] = RECEIVER_ACK_HEADER_0;
    ack_packet[1] = RECEIVER_ACK_HEADER_1;
    ack_packet[2] = cmd;
    ack_packet[3] = status;
    ack_packet[4] = receiver_calculate_checksum(&ack_packet[2], 2);

    if ((NULL != receiver) && (NULL != receiver->link))
    {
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
    sys_cmd_t cmd;

    if (len != RECEIVER_SYS_PAYLOAD_LEN)
    {
        return RECEIVER_ACK_ERROR;
    }

    cmd.motor_enabled = payload[0];
    if (!dispatcher_set_sys_cmd(&cmd))
    {
        return RECEIVER_ACK_ERROR;
    }

    DEBUG_LOG_RX("sys motor_enabled=%u", (unsigned int)cmd.motor_enabled);
    return RECEIVER_ACK_SUCCESS;
}

static uint8 receiver_handle_pid_tune_cmd(const uint8 *payload, uint8 len)
{
    pid_cmd_t cmd;
    uint8 polarity_offset;
    uint8 period_offset;
    int32 period_val;

    if ((len != RECEIVER_PID_PAYLOAD_LEN) && (len != RECEIVER_PID_PAYLOAD_LEN_LEGACY))
    {
        return RECEIVER_ACK_ERROR;
    }

    if (payload[0] >= RECEIVER_PID_COUNT)
    {
        return RECEIVER_ACK_ERROR;
    }

    cmd.id = (pid_id_t)payload[0];
    cmd.p = receiver_decode_float_le(&payload[1]);
    cmd.i = receiver_decode_float_le(&payload[5]);
    cmd.d = receiver_decode_float_le(&payload[9]);
    cmd.output_max = receiver_decode_float_le(&payload[13]);
    cmd.integrate_max = receiver_decode_float_le(&payload[17]);
    cmd.integrate_separation_err = receiver_decode_float_le(&payload[21]);
    cmd.err_max = receiver_decode_float_le(&payload[25]);
    cmd.output_limit_flag = payload[29];
    cmd.integrate_limit_flag = payload[30];
    cmd.integrate_separation_flag = payload[31];
    cmd.err_limit_flag = payload[32];
    if (len == RECEIVER_PID_PAYLOAD_LEN)
    {
        cmd.loop_enabled = (payload[33] != 0U) ? 1U : 0U;
        polarity_offset = 34;
        period_offset = 38;
    }
    else
    {
        cmd.loop_enabled = 1U;
        polarity_offset = 33;
        period_offset = 37;
    }

    cmd.polarity = receiver_decode_float_le(&payload[polarity_offset]);

    memcpy(&period_val, &payload[period_offset], sizeof(int32));
    cmd.period = period_val;

    if (!dispatcher_set_pid(&cmd))
    {
        return RECEIVER_ACK_ERROR;
    }

    DEBUG_LOG_RX("pid id=%d kp=%.3f ki=%.3f kd=%.3f out=%.3f int=%.3f sep=%.3f err=%.3f flags=[%u,%u,%u,%u] en=%u pol=%.3f period=%ld",
                 cmd.id,
                 cmd.p,
                 cmd.i,
                 cmd.d,
                 cmd.output_max,
                 cmd.integrate_max,
                 cmd.integrate_separation_err,
                 cmd.err_max,
                 (unsigned int)cmd.output_limit_flag,
                 (unsigned int)cmd.integrate_limit_flag,
                 (unsigned int)cmd.integrate_separation_flag,
                 (unsigned int)cmd.err_limit_flag,
                 (unsigned int)cmd.loop_enabled,
                 cmd.polarity,
                 (long)cmd.period);

    return RECEIVER_ACK_SUCCESS;
}

static uint8 receiver_handle_attitude_bias_cmd(const uint8 *payload, uint8 len)
{
    attitude_bias_cmd_t cmd;

    if (len != RECEIVER_ATTITUDE_BIAS_PAYLOAD_LEN)
    {
        return RECEIVER_ACK_ERROR;
    }

    cmd.roll_bias = receiver_decode_float_le(&payload[0]);
    cmd.pitch_bias = receiver_decode_float_le(&payload[4]);
    cmd.yaw_bias = receiver_decode_float_le(&payload[8]);

    if (!dispatcher_set_attitude_bias(&cmd))
    {
        return RECEIVER_ACK_ERROR;
    }

    DEBUG_LOG_RX("att_bias roll=%.3f pitch=%.3f yaw=%.3f",
                 cmd.roll_bias,
                 cmd.pitch_bias,
                 cmd.yaw_bias);

    return RECEIVER_ACK_SUCCESS;
}

static uint8 receiver_handle_height_cmd(const uint8 *payload, uint8 len)
{
    height_cmd_t cmd;

    if (len != RECEIVER_HEIGHT_PAYLOAD_LEN)
    {
        return RECEIVER_ACK_ERROR;
    }

    cmd.target_height = receiver_decode_float_le(&payload[0]);

    if (!dispatcher_set_height(&cmd))
    {
        return RECEIVER_ACK_ERROR;
    }

    DEBUG_LOG_RX("height target=%.3f", cmd.target_height);

    return RECEIVER_ACK_SUCCESS;
}

static uint8 receiver_handle_pilot_cmd(const uint8 *payload, uint8 len)
{
    pilot_cmd_t cmd;

    if (len != RECEIVER_PILOT_PAYLOAD_LEN)
    {
        return RECEIVER_ACK_ERROR;
    }

    cmd.hover_duty = receiver_decode_float_le(&payload[0]);

    if (!dispatcher_set_pilot(&cmd))
    {
        return RECEIVER_ACK_ERROR;
    }

    DEBUG_LOG_RX("pilot hover_duty=%.3f", cmd.hover_duty);

    return RECEIVER_ACK_SUCCESS;
}

static uint8 receiver_handle_car_comm_ctrl_cmd(const uint8 *payload, uint8 len)
{
    car_comm_ctrl_cmd_t cmd;

    if (len != RECEIVER_CAR_COMM_CTRL_PAYLOAD_LEN)
    {
        return RECEIVER_ACK_ERROR;
    }

    cmd.publish_enable = (payload[0] != 0U) ? 1U : 0U;

    if (!dispatcher_set_car_comm_ctrl(&cmd))
    {
        return RECEIVER_ACK_ERROR;
    }

    DEBUG_LOG_RX("car_comm publish_enable=%u", (unsigned int)cmd.publish_enable);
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
    case RECEIVER_CMD_ATTITUDE_BIAS:
        return receiver_handle_attitude_bias_cmd(payload, len);
    case RECEIVER_CMD_HEIGHT:
        return receiver_handle_height_cmd(payload, len);
    case RECEIVER_CMD_PILOT:
        return receiver_handle_pilot_cmd(payload, len);
    case RECEIVER_CMD_CAR_COMM_CTRL:
        return receiver_handle_car_comm_ctrl_cmd(payload, len);
    default:
        return RECEIVER_ACK_ERROR;
    }
}

static void receiver_consume_byte(receiver_t *recv, uint8 byte)
{
    if (NULL == recv)
    {
        return;
    }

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
            recv->expected_len = 0;
            recv->state = RECEIVER_STATE_ERROR;
            break;
        }

        recv->buffer[recv->buffer_index++] = byte;

        if (recv->buffer_index == 2)
        {
            if (recv->buffer[1] != RECEIVER_PACKET_HEADER_1)
            {
                DEBUG_LOG_RX_ERR("sync header1=0x%02X expected=0x%02X",
                                 recv->buffer[1],
                                 RECEIVER_PACKET_HEADER_1);
                recv->buffer_index = 0;
                recv->expected_len = 0;
                recv->state = RECEIVER_STATE_IDLE;
            }
            break;
        }

        if (recv->buffer_index == 4)
        {
            recv->expected_len = recv->buffer[3];
            if (recv->expected_len > RECEIVER_MAX_PAYLOAD_LEN)
            {
                DEBUG_LOG_RX_ERR("len cmd=0x%02X len=%u status=0x%02X",
                                 recv->buffer[2],
                                 recv->buffer[3],
                                 RECEIVER_ACK_ERROR);
                receiver_send_ack(recv, recv->buffer[2], RECEIVER_ACK_ERROR);
                recv->buffer_index = 0;
                recv->expected_len = 0;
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
                if (status != RECEIVER_ACK_SUCCESS)
                {
                    DEBUG_LOG_RX_ERR("apply cmd=0x%02X len=%u status=0x%02X",
                                     cmd,
                                     recv->buffer[3],
                                     status);
                }
                receiver_send_ack(recv, cmd, status);

                if (status == RECEIVER_ACK_SUCCESS)
                {
                    recv->state = RECEIVER_STATE_IDLE;
                }
                else
                {
                    recv->state = RECEIVER_STATE_IDLE;
                }
            }
            else
            {
                DEBUG_LOG_RX_ERR("checksum cmd=0x%02X len=%u recv=0x%02X calc=0x%02X",
                                 cmd,
                                 recv->buffer[3],
                                 frame_checksum,
                                 calc_checksum);
                receiver_send_ack(recv, cmd, RECEIVER_ACK_ERROR);
                recv->state = RECEIVER_STATE_IDLE;
            }

            recv->buffer_index = 0;
            recv->expected_len = 0;
        }
        break;

    case RECEIVER_STATE_COMPLETE:
    case RECEIVER_STATE_ERROR:
    default:
        recv->state = RECEIVER_STATE_IDLE;
        recv->buffer_index = 0;
        recv->expected_len = 0;
        break;
    }
}

uint8 receiver_init(receiver_t *receiver, data_link_t *link)
{
    if (NULL == receiver)
    {
        return 1;
    }

    receiver->state = RECEIVER_STATE_IDLE;
    receiver->buffer_index = 0;
    receiver->expected_len = 0;
    receiver->link = link;
    return 0;
}

receiver_state_enum receiver_get_state(receiver_t *receiver)
{
    return (NULL == receiver) ? RECEIVER_STATE_IDLE : receiver->state;
}

void receiver_reset(receiver_t *receiver)
{
    if (NULL == receiver)
    {
        return;
    }

    receiver->state = RECEIVER_STATE_IDLE;
    receiver->buffer_index = 0;
    receiver->expected_len = 0;
}

void receiver_service(receiver_t *receiver)
{
    uint8 buffer[32];
    uint32 read_len;
    uint32 i;

    if ((NULL == receiver) || (NULL == receiver->link))
    {
        return;
    }

    do
    {
        read_len = data_link_read(receiver->link, buffer, sizeof(buffer));

        for (i = 0; i < read_len; i++)
        {
            receiver_consume_byte(receiver, buffer[i]);
        }
    } while (read_len == sizeof(buffer));
}

void receiver_poll_task(receiver_t *receiver)
{
    receiver_service(receiver);
}

uint8 receiver_manager_register(receiver_t *receiver)
{
    uint32 i;

    if ((NULL == receiver) || (NULL == receiver->link))
    {
        return 1;
    }

    for (i = 0; i < s_receiver_count; i++)
    {
        if (s_receivers[i] == receiver)
        {
            return 0;
        }
    }

    if (s_receiver_count >= RECEIVER_MANAGER_MAX_INSTANCES)
    {
        return 1;
    }

    s_receivers[s_receiver_count++] = receiver;
    return 0;
}

void receiver_manager_clear(void)
{
    uint32 i;

    for (i = 0; i < RECEIVER_MANAGER_MAX_INSTANCES; i++)
    {
        s_receivers[i] = NULL;
    }

    s_receiver_count = 0;
}

void receiver_service_all(void)
{
    uint32 i;

    for (i = 0; i < s_receiver_count; i++)
    {
        receiver_service(s_receivers[i]);
    }
}
