#include "car_dispatcher.h"

#include <string.h>

void car_dispatcher_init(car_dispatcher_t *dispatcher)
{
    if (NULL == dispatcher)
    {
        return;
    }

    memset(dispatcher, 0, sizeof(*dispatcher));
}

uint8 car_dispatcher_register(car_dispatcher_t *dispatcher, uint8 cmd, car_dispatcher_handler_t handler)
{
    uint32 i;

    if ((NULL == dispatcher) || (NULL == handler))
    {
        return 1;
    }

    for (i = 0; i < dispatcher->count; i++)
    {
        if (dispatcher->entries[i].cmd == cmd)
        {
            dispatcher->entries[i].handler = handler;
            return 0;
        }
    }

    if (dispatcher->count >= 8u)
    {
        return 1;
    }

    dispatcher->entries[dispatcher->count].cmd = cmd;
    dispatcher->entries[dispatcher->count].handler = handler;
    dispatcher->count++;
    return 0;
}

uint8 car_dispatcher_dispatch(car_dispatcher_t *dispatcher, void *ctx, uint8 cmd, const uint8 *payload, uint16 len)
{
    uint32 i;

    if (NULL == dispatcher)
    {
        return 1;
    }

    for (i = 0; i < dispatcher->count; i++)
    {
        if (dispatcher->entries[i].cmd == cmd)
        {
            return dispatcher->entries[i].handler(ctx, payload, len);
        }
    }

    return 1;
}
