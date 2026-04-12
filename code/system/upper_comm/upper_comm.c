/*********************************************************************************************************************
 * 文件名称          upper_comm
 * 设计说明          基于 data_link 面向对象接口实现底层硬件解耦
 ********************************************************************************************************************/

#include "upper_comm.h"

#include <string.h>

#include "dispatcher/upper_dispatcher.h"
#include "protocol/upper_protocol.h"

static upper_comm_t *s_upper_comms[UPPER_COMM_MANAGER_MAX_INSTANCES];
static uint32 s_upper_comm_count = 0;

static void upper_comm_send_ack(upper_comm_t *comm, uint8 cmd, uint8 status)
{
    uint8 ack_packet[UPPER_PROTOCOL_ACK_FRAME_SIZE];

    if ((NULL == comm) || (NULL == comm->link))
    {
        return;
    }

    if (upper_protocol_pack_ack(cmd, status, ack_packet, sizeof(ack_packet)) == UPPER_PROTOCOL_ACK_FRAME_SIZE)
    {
        data_link_send(comm->link, ack_packet, UPPER_PROTOCOL_ACK_FRAME_SIZE);
    }
}

static float upper_comm_decode_float_le(const uint8 *bytes)
{
    float out;
    memcpy(&out, bytes, sizeof(float));
    return out;
}

static uint8 upper_comm_handle_sys_ctrl_cmd(const uint8 *payload, uint8 len)
{
    upper_sys_cmd_t cmd;

    if (len != UPPER_COMM_SYS_PAYLOAD_LEN)
    {
        return UPPER_COMM_ACK_ERROR;
    }

    cmd.motor_enabled = payload[0];
    if (!upper_dispatcher_set_sys_cmd(&cmd))
    {
        return UPPER_COMM_ACK_ERROR;
    }

    DEBUG_LOG_RX("sys motor_enabled=%u", (unsigned int)cmd.motor_enabled);
    return UPPER_COMM_ACK_SUCCESS;
}

static uint8 upper_comm_handle_pid_tune_cmd(const uint8 *payload, uint8 len)
{
    upper_pid_cmd_t cmd;
    uint8 polarity_offset;
    uint8 period_offset;
    int32 period_val;

    if ((len != UPPER_COMM_PID_PAYLOAD_LEN) && (len != UPPER_COMM_PID_PAYLOAD_LEN_LEGACY))
    {
        return UPPER_COMM_ACK_ERROR;
    }

    if (payload[0] >= UPPER_COMM_PID_COUNT)
    {
        return UPPER_COMM_ACK_ERROR;
    }

    cmd.id = (upper_pid_id_t)payload[0];
    cmd.p = upper_comm_decode_float_le(&payload[1]);
    cmd.i = upper_comm_decode_float_le(&payload[5]);
    cmd.d = upper_comm_decode_float_le(&payload[9]);
    cmd.output_max = upper_comm_decode_float_le(&payload[13]);
    cmd.integrate_max = upper_comm_decode_float_le(&payload[17]);
    cmd.integrate_separation_err = upper_comm_decode_float_le(&payload[21]);
    cmd.err_max = upper_comm_decode_float_le(&payload[25]);
    cmd.output_limit_flag = payload[29];
    cmd.integrate_limit_flag = payload[30];
    cmd.integrate_separation_flag = payload[31];
    cmd.err_limit_flag = payload[32];
    if (len == UPPER_COMM_PID_PAYLOAD_LEN)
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

    cmd.polarity = upper_comm_decode_float_le(&payload[polarity_offset]);

    memcpy(&period_val, &payload[period_offset], sizeof(int32));
    cmd.period = period_val;

    if (!upper_dispatcher_set_pid(&cmd))
    {
        return UPPER_COMM_ACK_ERROR;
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

    return UPPER_COMM_ACK_SUCCESS;
}

static uint8 upper_comm_handle_attitude_bias_cmd(const uint8 *payload, uint8 len)
{
    upper_attitude_bias_cmd_t cmd;

    if (len != UPPER_COMM_ATTITUDE_BIAS_PAYLOAD_LEN)
    {
        return UPPER_COMM_ACK_ERROR;
    }

    cmd.roll_bias = upper_comm_decode_float_le(&payload[0]);
    cmd.pitch_bias = upper_comm_decode_float_le(&payload[4]);
    cmd.yaw_bias = upper_comm_decode_float_le(&payload[8]);

    if (!upper_dispatcher_set_attitude_bias(&cmd))
    {
        return UPPER_COMM_ACK_ERROR;
    }

    DEBUG_LOG_RX("att_bias roll=%.3f pitch=%.3f yaw=%.3f",
                 cmd.roll_bias,
                 cmd.pitch_bias,
                 cmd.yaw_bias);

    return UPPER_COMM_ACK_SUCCESS;
}

static uint8 upper_comm_handle_height_cmd(const uint8 *payload, uint8 len)
{
    upper_height_cmd_t cmd;

    if (len != UPPER_COMM_HEIGHT_PAYLOAD_LEN)
    {
        return UPPER_COMM_ACK_ERROR;
    }

    cmd.target_height = upper_comm_decode_float_le(&payload[0]);

    if (!upper_dispatcher_set_height(&cmd))
    {
        return UPPER_COMM_ACK_ERROR;
    }

    DEBUG_LOG_RX("height target=%.3f", cmd.target_height);

    return UPPER_COMM_ACK_SUCCESS;
}

static uint8 upper_comm_handle_pilot_cmd(const uint8 *payload, uint8 len)
{
    upper_pilot_cmd_t cmd;

    if (len != UPPER_COMM_PILOT_PAYLOAD_LEN)
    {
        return UPPER_COMM_ACK_ERROR;
    }

    cmd.hover_duty = upper_comm_decode_float_le(&payload[0]);

    if (!upper_dispatcher_set_pilot(&cmd))
    {
        return UPPER_COMM_ACK_ERROR;
    }

    DEBUG_LOG_RX("pilot hover_duty=%.3f", cmd.hover_duty);

    return UPPER_COMM_ACK_SUCCESS;
}

static uint8 upper_comm_handle_car_comm_ctrl_cmd(const uint8 *payload, uint8 len)
{
    upper_car_comm_ctrl_cmd_t cmd;

    if (len != UPPER_COMM_CAR_COMM_CTRL_PAYLOAD_LEN)
    {
        return UPPER_COMM_ACK_ERROR;
    }

    cmd.publish_enable = (payload[0] != 0U) ? 1U : 0U;

    if (!upper_dispatcher_set_car_comm_ctrl(&cmd))
    {
        return UPPER_COMM_ACK_ERROR;
    }

    DEBUG_LOG_RX("car_comm publish_enable=%u", (unsigned int)cmd.publish_enable);
    return UPPER_COMM_ACK_SUCCESS;
}

static uint8 upper_comm_apply_frame(upper_comm_t *comm)
{
    uint8 cmd = comm->buffer[2];
    uint8 len = comm->buffer[3];
    const uint8 *payload = &comm->buffer[4];

    switch ((upper_comm_cmd_enum)cmd)
    {
    case UPPER_COMM_CMD_SYS_CTRL:
        return upper_comm_handle_sys_ctrl_cmd(payload, len);
    case UPPER_COMM_CMD_PID_TUNE:
        return upper_comm_handle_pid_tune_cmd(payload, len);
    case UPPER_COMM_CMD_ATTITUDE_BIAS:
        return upper_comm_handle_attitude_bias_cmd(payload, len);
    case UPPER_COMM_CMD_HEIGHT:
        return upper_comm_handle_height_cmd(payload, len);
    case UPPER_COMM_CMD_PILOT:
        return upper_comm_handle_pilot_cmd(payload, len);
    case UPPER_COMM_CMD_CAR_COMM_CTRL:
        return upper_comm_handle_car_comm_ctrl_cmd(payload, len);
    default:
        return UPPER_COMM_ACK_ERROR;
    }
}

static void upper_comm_consume_byte(upper_comm_t *comm, uint8 byte)
{
    if (NULL == comm)
    {
        return;
    }

    switch (comm->state)
    {
    case UPPER_COMM_STATE_IDLE:
        if (byte == UPPER_PROTOCOL_HEADER_0)
        {
            comm->buffer[0] = byte;
            comm->buffer_index = 1;
            comm->expected_len = 0;
            comm->state = UPPER_COMM_STATE_RECEIVING;
        }
        break;

    case UPPER_COMM_STATE_RECEIVING:
        if (comm->buffer_index >= UPPER_COMM_MAX_PACKET_SIZE)
        {
            comm->buffer_index = 0;
            comm->expected_len = 0;
            comm->state = UPPER_COMM_STATE_ERROR;
            break;
        }

        comm->buffer[comm->buffer_index++] = byte;

        if (comm->buffer_index == 2)
        {
            if (comm->buffer[1] != UPPER_PROTOCOL_HEADER_1)
            {
                DEBUG_LOG_RX_ERR("sync header1=0x%02X expected=0x%02X",
                                 comm->buffer[1],
                                 UPPER_PROTOCOL_HEADER_1);
                comm->buffer_index = 0;
                comm->expected_len = 0;
                comm->state = UPPER_COMM_STATE_IDLE;
            }
            break;
        }

        if (comm->buffer_index == 4)
        {
            comm->expected_len = comm->buffer[3];
            if (comm->expected_len > UPPER_COMM_MAX_PAYLOAD_LEN)
            {
                DEBUG_LOG_RX_ERR("len cmd=0x%02X len=%u status=0x%02X",
                                 comm->buffer[2],
                                 comm->buffer[3],
                                 UPPER_COMM_ACK_ERROR);
                upper_comm_send_ack(comm, comm->buffer[2], UPPER_COMM_ACK_ERROR);
                comm->buffer_index = 0;
                comm->expected_len = 0;
                comm->state = UPPER_COMM_STATE_ERROR;
            }
            break;
        }

        if (comm->buffer_index >= (uint32)(5 + comm->expected_len))
        {
            uint8 frame_checksum = comm->buffer[4 + comm->expected_len];
            uint8 calc_checksum = upper_protocol_calculate_checksum(&comm->buffer[2], (uint32)(2 + comm->expected_len));
            uint8 cmd = comm->buffer[2];
            if (frame_checksum == calc_checksum)
            {
                uint8 status = upper_comm_apply_frame(comm);
                if (status != UPPER_COMM_ACK_SUCCESS)
                {
                    DEBUG_LOG_RX_ERR("apply cmd=0x%02X len=%u status=0x%02X",
                                     cmd,
                                     comm->buffer[3],
                                     status);
                }
                upper_comm_send_ack(comm, cmd, status);
                comm->state = UPPER_COMM_STATE_IDLE;
            }
            else
            {
                DEBUG_LOG_RX_ERR("checksum cmd=0x%02X len=%u recv=0x%02X calc=0x%02X",
                                 cmd,
                                 comm->buffer[3],
                                 frame_checksum,
                                 calc_checksum);
                upper_comm_send_ack(comm, cmd, UPPER_COMM_ACK_ERROR);
                comm->state = UPPER_COMM_STATE_IDLE;
            }

            comm->buffer_index = 0;
            comm->expected_len = 0;
        }
        break;

    case UPPER_COMM_STATE_COMPLETE:
    case UPPER_COMM_STATE_ERROR:
    default:
        comm->state = UPPER_COMM_STATE_IDLE;
        comm->buffer_index = 0;
        comm->expected_len = 0;
        break;
    }
}

uint8 upper_comm_init(upper_comm_t *comm, data_link_t *link)
{
    if (NULL == comm)
    {
        return 1;
    }

    comm->state = UPPER_COMM_STATE_IDLE;
    comm->buffer_index = 0;
    comm->expected_len = 0;
    comm->link = link;
    return 0;
}

upper_comm_state_enum upper_comm_get_state(upper_comm_t *comm)
{
    return (NULL == comm) ? UPPER_COMM_STATE_IDLE : comm->state;
}

void upper_comm_reset(upper_comm_t *comm)
{
    if (NULL == comm)
    {
        return;
    }

    comm->state = UPPER_COMM_STATE_IDLE;
    comm->buffer_index = 0;
    comm->expected_len = 0;
}

void upper_comm_service(upper_comm_t *comm)
{
    uint8 buffer[32];
    uint32 read_len;
    uint32 i;

    if ((NULL == comm) || (NULL == comm->link))
    {
        return;
    }

    do
    {
        read_len = data_link_read(comm->link, buffer, sizeof(buffer));

        for (i = 0; i < read_len; i++)
        {
            upper_comm_consume_byte(comm, buffer[i]);
        }
    } while (read_len == sizeof(buffer));
}

void upper_comm_poll_task(upper_comm_t *comm)
{
    upper_comm_service(comm);
}

uint8 upper_comm_manager_register(upper_comm_t *comm)
{
    uint32 i;

    if ((NULL == comm) || (NULL == comm->link))
    {
        return 1;
    }

    for (i = 0; i < s_upper_comm_count; i++)
    {
        if (s_upper_comms[i] == comm)
        {
            return 0;
        }
    }

    if (s_upper_comm_count >= UPPER_COMM_MANAGER_MAX_INSTANCES)
    {
        return 1;
    }

    s_upper_comms[s_upper_comm_count++] = comm;
    return 0;
}

void upper_comm_manager_clear(void)
{
    uint32 i;

    for (i = 0; i < UPPER_COMM_MANAGER_MAX_INSTANCES; i++)
    {
        s_upper_comms[i] = NULL;
    }

    s_upper_comm_count = 0;
}

void upper_comm_service_all(void)
{
    uint32 i;

    for (i = 0; i < s_upper_comm_count; i++)
    {
        upper_comm_service(s_upper_comms[i]);
    }
}
