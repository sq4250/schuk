#ifndef _SYSTEM_UPPER_PROTOCOL_H_
#define _SYSTEM_UPPER_PROTOCOL_H_

#include "zf_common_typedef.h"

#define UPPER_PROTOCOL_HEADER_0           (0xAA)
#define UPPER_PROTOCOL_HEADER_1           (0x55)
#define UPPER_PROTOCOL_ACK_HEADER_0       (0xBB)
#define UPPER_PROTOCOL_ACK_HEADER_1       (0x66)
#define UPPER_PROTOCOL_MAX_PAYLOAD_LEN    (64)
#define UPPER_PROTOCOL_MAX_FRAME_SIZE     (2 + 1 + 1 + UPPER_PROTOCOL_MAX_PAYLOAD_LEN + 1)
#define UPPER_PROTOCOL_ACK_FRAME_SIZE     (5)

#ifdef __cplusplus
extern "C"
{
#endif

uint8 upper_protocol_calculate_checksum(const uint8 *data, uint32 len);
uint32 upper_protocol_pack_ack(uint8 cmd, uint8 status, uint8 *out, uint32 out_cap);

#ifdef __cplusplus
}
#endif

#endif
