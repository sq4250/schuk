#ifndef _SYSTEM_CAR_DISPATCHER_H_
#define _SYSTEM_CAR_DISPATCHER_H_

#include "zf_common_typedef.h"

typedef uint8 (*car_dispatcher_handler_t)(void *ctx, const uint8 *payload, uint16 len);

typedef struct
{
    uint8 cmd;
    car_dispatcher_handler_t handler;
} car_dispatcher_entry_t;

typedef struct
{
    car_dispatcher_entry_t entries[8];
    uint32 count;
} car_dispatcher_t;

#ifdef __cplusplus
extern "C"
{
#endif

void car_dispatcher_init(car_dispatcher_t *dispatcher);
uint8 car_dispatcher_register(car_dispatcher_t *dispatcher, uint8 cmd, car_dispatcher_handler_t handler);
uint8 car_dispatcher_dispatch(car_dispatcher_t *dispatcher, void *ctx, uint8 cmd, const uint8 *payload, uint16 len);

#ifdef __cplusplus
}
#endif

#endif
