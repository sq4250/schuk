#include "car_protocol.h"

#include <string.h>

static uint8 car_protocol_calc_checksum(const uint8 *data, uint16 len)
{
    uint8 checksum = 0;
    uint16 i;

    for (i = 0; i < len; i++)
    {
        checksum ^= data[i];
    }

    return checksum;
}

uint8 car_protocol_init(car_protocol_t *protocol, car_protocol_frame_handler_t frame_handler, void *frame_handler_ctx)
{
    if (NULL == protocol)
    {
        return 1;
    }

    memset(protocol, 0, sizeof(*protocol));
    protocol->frame_handler = frame_handler;
    protocol->frame_handler_ctx = frame_handler_ctx;
    protocol->state = CAR_PROTOCOL_STATE_IDLE;
    return 0;
}

void car_protocol_reset(car_protocol_t *protocol)
{
    if (NULL == protocol)
    {
        return;
    }

    protocol->buffer_index = 0;
    protocol->expected_len = 0;
    protocol->state = CAR_PROTOCOL_STATE_IDLE;
}

uint8 car_protocol_consume_byte(car_protocol_t *protocol, uint8 byte)
{
    uint8 checksum;

    if (NULL == protocol)
    {
        return 1;
    }

    switch (protocol->state)
    {
    case CAR_PROTOCOL_STATE_IDLE:
        if (byte == CAR_PROTOCOL_HEADER_0)
        {
            protocol->buffer[0] = byte;
            protocol->buffer_index = 1;
            protocol->expected_len = 0;
            protocol->state = CAR_PROTOCOL_STATE_RECEIVING;
        }
        break;

    case CAR_PROTOCOL_STATE_RECEIVING:
        if (protocol->buffer_index >= CAR_PROTOCOL_MAX_FRAME_SIZE)
        {
            car_protocol_reset(protocol);
            return 1;
        }

        protocol->buffer[protocol->buffer_index++] = byte;

        if (protocol->buffer_index == 2)
        {
            if (protocol->buffer[1] != CAR_PROTOCOL_HEADER_1)
            {
                car_protocol_reset(protocol);
            }
            break;
        }

        if (protocol->buffer_index == 4)
        {
            protocol->expected_len = protocol->buffer[3];
            if (protocol->expected_len > CAR_PROTOCOL_MAX_PAYLOAD_LEN)
            {
                car_protocol_reset(protocol);
                return 1;
            }
            break;
        }

        if (protocol->buffer_index >= (uint16)(5 + protocol->expected_len))
        {
            checksum = car_protocol_calc_checksum(&protocol->buffer[2], (uint16)(2 + protocol->expected_len));
            if (checksum == protocol->buffer[4 + protocol->expected_len])
            {
                if (NULL != protocol->frame_handler)
                {
                    protocol->frame_handler(protocol->frame_handler_ctx,
                                            protocol->buffer[2],
                                            &protocol->buffer[4],
                                            protocol->expected_len);
                }
                car_protocol_reset(protocol);
                return 0;
            }

            car_protocol_reset(protocol);
            return 1;
        }
        break;

    default:
        car_protocol_reset(protocol);
        break;
    }

    return 0;
}

uint32 car_protocol_pack(car_protocol_t *protocol, uint8 cmd, const uint8 *payload, uint16 len, uint8 *out, uint32 out_cap)
{
    uint32 frame_len;
    uint8 checksum;

    (void)protocol;

    if ((NULL == out) || (len > CAR_PROTOCOL_MAX_PAYLOAD_LEN) || ((len > 0u) && (NULL == payload)))
    {
        return 0;
    }

    frame_len = (uint32)(2 + 1 + 1 + len + 1);
    if (out_cap < frame_len)
    {
        return 0;
    }

    out[0] = CAR_PROTOCOL_HEADER_0;
    out[1] = CAR_PROTOCOL_HEADER_1;
    out[2] = cmd;
    out[3] = (uint8)len;

    if ((len > 0u) && (NULL != payload))
    {
        memcpy(&out[4], payload, len);
    }

    checksum = car_protocol_calc_checksum(&out[2], (uint16)(2 + len));
    out[4 + len] = checksum;
    return frame_len;
}
