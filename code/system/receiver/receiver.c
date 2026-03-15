/*********************************************************************************************************************
 * 文件名称          receiver
 * 设计说明          基于 comm_channel 面向对象接口实现底层硬件解耦
 ********************************************************************************************************************/

#include "receiver.h"
#include <stdio.h>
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

#if RECEIVER_DEBUG_LOG
static void receiver_debug_dump_bytes(const char *tag, const uint8 *data, uint32 len)
{
    uint32 i;
    if ((NULL == tag) || (NULL == data))
    {
        return;
    }

    printf("[Receiver][%s] len=%u data:", tag, (unsigned int)len);
    for (i = 0; i < len; i++)
    {
        printf(" %02X", data[i]);
    }
    printf("\r\n");
}
#endif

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
#if RECEIVER_DEBUG_LOG
        receiver_debug_dump_bytes("ACK_TX", ack_packet, RECEIVER_ACK_PACKET_SIZE);
#endif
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

#if RECEIVER_DEBUG_LOG
    printf("[SYS CMD] motor_enabled: %d\r\n", cmd.motor_enabled);
#endif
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

#if RECEIVER_DEBUG_LOG
    printf("[PID CMD] id: %d, p: %.3f, i: %.3f, d: %.3f\r\n", cmd.id, cmd.p, cmd.i, cmd.d);
    printf("          out_max: %.3f, int_max: %.3f, sep_err: %.3f, err_max: %.3f\r\n",
           cmd.output_max, cmd.integrate_max, cmd.integrate_separation_err, cmd.err_max);
    printf("          flags:[out:%d, int:%d, sep:%d, err:%d], en:%d, pol: %.3f\r\n",
           cmd.output_limit_flag, cmd.integrate_limit_flag, cmd.integrate_separation_flag,
           cmd.err_limit_flag, cmd.loop_enabled, cmd.polarity);
#endif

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

#if RECEIVER_DEBUG_LOG
    printf("[ATT BIAS CMD] roll: %.3f, pitch: %.3f, yaw: %.3f\r\n",
           cmd.roll_bias,
           cmd.pitch_bias,
           cmd.yaw_bias);
#endif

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

#if RECEIVER_DEBUG_LOG
    printf("[HEIGHT CMD] target: %.3f\r\n", cmd.target_height);
#endif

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
#if RECEIVER_DEBUG_LOG
            printf("[Receiver][SYNC] header0=0x%02X\r\n", byte);
#endif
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
#if RECEIVER_DEBUG_LOG
                printf("[Receiver][SYNC_ERR] header1=0x%02X expected=0x%02X\r\n",
                       recv->buffer[1],
                       RECEIVER_PACKET_HEADER_1);
#endif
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
#if RECEIVER_DEBUG_LOG
                printf("[Receiver][LEN_ERR] cmd=0x%02X len=%u status=0x%02X\r\n",
                       recv->buffer[2],
                       recv->buffer[3],
                       RECEIVER_ACK_ERROR);
#endif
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
#if RECEIVER_DEBUG_LOG
                printf("[Receiver][%s] cmd=0x%02X len=%u status=0x%02X\r\n",
                       (status == RECEIVER_ACK_SUCCESS) ? "OK" : "CMD_ERR",
                       cmd,
                       recv->buffer[3],
                       status);
#endif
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
#if RECEIVER_DEBUG_LOG
                printf("[Receiver][CHECKSUM_ERR] cmd=0x%02X len=%u recv=0x%02X calc=0x%02X\r\n",
                       cmd,
                       recv->buffer[3],
                       frame_checksum,
                       calc_checksum);
#endif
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

#if RECEIVER_DEBUG_LOG
        if (read_len > 0)
        {
            receiver_debug_dump_bytes("RX_RAW", buffer, read_len);
            if (read_len == sizeof(buffer))
            {
                printf("[Receiver][WARN] rx chunk full(%u), possible pending bytes\r\n", (unsigned int)read_len);
            }
        }
#endif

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
