#ifndef _SYSTEM_CAR_PROTOCOL_H_
#define _SYSTEM_CAR_PROTOCOL_H_

#include "zf_common_typedef.h"

#define CAR_PROTOCOL_HEADER_0           (0xAA)
#define CAR_PROTOCOL_HEADER_1           (0x55)
#define CAR_PROTOCOL_MAX_PAYLOAD_LEN    (64)
#define CAR_PROTOCOL_MAX_FRAME_SIZE     (2 + 1 + 1 + CAR_PROTOCOL_MAX_PAYLOAD_LEN + 1)

typedef void (*car_protocol_frame_handler_t)(void *ctx, uint8 cmd, const uint8 *payload, uint16 len);

typedef enum
{
    CAR_PROTOCOL_STATE_IDLE,
    CAR_PROTOCOL_STATE_RECEIVING
} car_protocol_state_t;

typedef struct
{
    car_protocol_frame_handler_t frame_handler;
    void *frame_handler_ctx;
    uint8 buffer[CAR_PROTOCOL_MAX_FRAME_SIZE];
    uint16 buffer_index;
    uint16 expected_len;
    car_protocol_state_t state;
} car_protocol_t;

#ifdef __cplusplus
extern "C"
{
#endif

uint8 car_protocol_init(car_protocol_t *protocol, car_protocol_frame_handler_t frame_handler, void *frame_handler_ctx);
void car_protocol_reset(car_protocol_t *protocol);
uint8 car_protocol_consume_byte(car_protocol_t *protocol, uint8 byte);
uint32 car_protocol_pack(car_protocol_t *protocol, uint8 cmd, const uint8 *payload, uint16 len, uint8 *out, uint32 out_cap);

#ifdef __cplusplus
}
#endif

#endif
