#include "upper_protocol.h"

uint8 upper_protocol_calculate_checksum(const uint8 *data, uint32 len)
{
    uint8 checksum = 0;
    uint32 i;

    if (NULL == data)
    {
        return 0;
    }

    for (i = 0; i < len; i++)
    {
        checksum ^= data[i];
    }

    return checksum;
}

uint32 upper_protocol_pack_ack(uint8 cmd, uint8 status, uint8 *out, uint32 out_cap)
{
    if ((NULL == out) || (out_cap < UPPER_PROTOCOL_ACK_FRAME_SIZE))
    {
        return 0;
    }

    out[0] = UPPER_PROTOCOL_ACK_HEADER_0;
    out[1] = UPPER_PROTOCOL_ACK_HEADER_1;
    out[2] = cmd;
    out[3] = status;
    out[4] = upper_protocol_calculate_checksum(&out[2], 2);

    return UPPER_PROTOCOL_ACK_FRAME_SIZE;
}
