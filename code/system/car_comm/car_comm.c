#include "car_comm.h"

#include <string.h>

#include "zf_common_headfile.h"
#include "protocol/car_protocol.h"
#include "dispatcher/car_dispatcher.h"
#include "wifi_uart.h"

#define CAR_CMD_MSG                     (0x10)
#define CAR_CMD_VEL                     (0x20)
#define CAR_COMM_SERVICE_READ_CHUNK     (32)
#define CAR_COMM_MANAGER_MAX_INSTANCES  (8)
#define CAR_MSG_BASE_PAYLOAD_LEN        (20u)
#define CAR_MSG_POINT_BYTES             (8u)
#define CAR_MSG_MAX_PAYLOAD_LEN         (CAR_MSG_BASE_PAYLOAD_LEN + (uint16)CAR_MSG_POINT_MAX * CAR_MSG_POINT_BYTES)

typedef struct
{
    uint32 rx_bytes;
    uint32 tx_bytes;
    uint32 dropped_bytes;
    uint32 frame_tx_failures;
    uint32 dispatch_failures;
} car_comm_stats_t;

typedef struct
{
    tuple_f_t vel;
    uint8 vel_valid;
} car_data_t;

typedef struct
{
    car_comm_t *owner;
    data_link_t *link;
    car_protocol_t protocol;
    car_dispatcher_t dispatcher;
    car_comm_stats_t stats;
    car_data_t data;
} car_comm_core_t;

static car_comm_t *s_car_comms[CAR_COMM_MANAGER_MAX_INSTANCES];
static car_comm_core_t s_car_comm_cores[CAR_COMM_MANAGER_MAX_INSTANCES];
static uint32 s_car_comm_count = 0;

static car_comm_core_t *car_comm_find_core(const car_comm_t *comm)
{
    uint32 i;

    if (NULL == comm)
    {
        return NULL;
    }

    for (i = 0; i < CAR_COMM_MANAGER_MAX_INSTANCES; i++)
    {
        if (s_car_comm_cores[i].owner == comm)
        {
            return &s_car_comm_cores[i];
        }
    }

    return NULL;
}

static car_comm_core_t *car_comm_get_core(const car_comm_t *comm)
{
    if ((NULL != comm) && (NULL != comm->core))
    {
        return (car_comm_core_t *)comm->core;
    }

    return car_comm_find_core(comm);
}

static car_comm_core_t *car_comm_acquire_core(car_comm_t *comm)
{
    car_comm_core_t *core;
    uint32 i;

    core = car_comm_find_core(comm);
    if (NULL != core)
    {
        return core;
    }

    for (i = 0; i < CAR_COMM_MANAGER_MAX_INSTANCES; i++)
    {
        if (NULL == s_car_comm_cores[i].owner)
        {
            s_car_comm_cores[i].owner = comm;
            return &s_car_comm_cores[i];
        }
    }

    return NULL;
}

static uint8 car_comm_register_instance(car_comm_t *comm)
{
    uint32 i;

    for (i = 0; i < s_car_comm_count; i++)
    {
        if (s_car_comms[i] == comm)
        {
            return 0;
        }
    }

    if (s_car_comm_count >= CAR_COMM_MANAGER_MAX_INSTANCES)
    {
        return 1;
    }

    s_car_comms[s_car_comm_count++] = comm;
    return 0;
}

car_comm_t *car_comm_get_default(void)
{
    if (0u == s_car_comm_count)
    {
        return NULL;
    }

    return s_car_comms[0];
}

static uint32 car_comm_send_raw(car_comm_core_t *core, const uint8 *buf, uint32 len)
{
    uint32 sent_len;
    uint32 remain_len;

    if ((NULL == core) || (NULL == buf) || (0u == len))
    {
        return 0;
    }

    // if ((NULL == core) || (NULL == core->link) || (NULL == buf) || (0u == len))
    // {
    //     return 0;
    // }

    // sent_len = data_link_send(core->link, buf, len);
    remain_len = wifi_uart_send_buffer(buf, len);
    sent_len = len - remain_len;
    core->stats.tx_bytes += sent_len;
    return sent_len;
}

static uint32 car_comm_send_cmd(car_comm_core_t *core, uint8 cmd, const uint8 *payload, uint16 len)
{
    uint8 frame_buffer[CAR_PROTOCOL_MAX_FRAME_SIZE];
    uint32 frame_len;

    if (NULL == core)
    {
        return 0;
    }

    // if ((NULL == core) || (NULL == core->link))
    // {
    //     return 0;
    // }

    frame_len = car_protocol_pack(&core->protocol, cmd, payload, len, frame_buffer, sizeof(frame_buffer));
    if (0u == frame_len)
    {
        core->stats.frame_tx_failures++;
        return 0;
    }

    return car_comm_send_raw(core, frame_buffer, frame_len);
}

static uint8 car_comm_handle_vel(void *ctx, const uint8 *payload, uint16 len)
{
    car_comm_core_t *core = (car_comm_core_t *)ctx;

    if ((NULL == core) || (NULL == payload) || (len != sizeof(tuple_f_t)))
    {
        return 1;
    }

    memcpy(&core->data.vel, payload, sizeof(tuple_f_t));
    core->data.vel_valid = 1;
    return 0;
}

static void car_comm_on_frame(void *ctx, uint8 cmd, const uint8 *payload, uint16 len)
{
    car_comm_core_t *core = (car_comm_core_t *)ctx;

    if (NULL == core)
    {
        return;
    }

    if (car_dispatcher_dispatch(&core->dispatcher, core, cmd, payload, len) != 0u)
    {
        core->stats.dispatch_failures++;
    }
}

static void car_comm_service_one(car_comm_t *comm)
{
    car_comm_core_t *core = car_comm_get_core(comm);
    uint8 buffer[CAR_COMM_SERVICE_READ_CHUNK];
    uint32 read_len;
    uint32 i;

    if (NULL == core)
    {
        return;
    }

    // if ((NULL == core) || (NULL == core->link))
    // {
    //     return;
    // }

    do
    {
        // read_len = data_link_read(core->link, buffer, sizeof(buffer));
        read_len = wifi_uart_read_buffer(buffer, sizeof(buffer));
        core->stats.rx_bytes += read_len;

        for (i = 0; i < read_len; i++)
        {
            if (car_protocol_consume_byte(&core->protocol, buffer[i]) != 0u)
            {
                core->stats.dropped_bytes++;
            }
        }
    } while (read_len == sizeof(buffer));
}

// uint8 car_comm_init(car_comm_t *comm, data_link_t *link)
uint8 car_comm_init(car_comm_t *comm)
{
    car_comm_core_t *core;

    if (NULL == comm)
    {
        return 1;
    }

    // if ((NULL == comm) || (NULL == link))
    // {
    //     return 1;
    // }

    core = car_comm_acquire_core(comm);
    if (NULL == core)
    {
        return 1;
    }

    memset(core, 0, sizeof(*core));
    core->owner = comm;
    // core->link = link;
    core->link = NULL;

    car_dispatcher_init(&core->dispatcher);
    if (car_dispatcher_register(&core->dispatcher, CAR_CMD_VEL, car_comm_handle_vel) != 0u)
    {
        return 1;
    }

    if (car_protocol_init(&core->protocol, car_comm_on_frame, core) != 0u)
    {
        return 1;
    }

    comm->core = core;
    return car_comm_register_instance(comm);
}

uint32 car_comm_send_msg(car_comm_t *comm, const car_msg_t *msg)
{
    car_comm_core_t *core = car_comm_get_core(comm);
    uint8 payload[CAR_MSG_MAX_PAYLOAD_LEN];
    uint16 payload_len;

    if ((NULL == core) || (NULL == msg) || (msg->point_n > CAR_MSG_POINT_MAX))
    {
        return 0;
    }

    memset(payload, 0, sizeof(payload));

    memcpy(&payload[0], &msg->pos.x, sizeof(float));
    memcpy(&payload[4], &msg->pos.y, sizeof(float));
    memcpy(&payload[8], &msg->dir.x, sizeof(float));
    memcpy(&payload[12], &msg->dir.y, sizeof(float));
    payload[16] = msg->point_n;

    if (msg->point_n > 0u)
    {
        memcpy(&payload[20], &msg->points[0], (uint32)msg->point_n * CAR_MSG_POINT_BYTES);
    }

    payload_len = (uint16)(CAR_MSG_BASE_PAYLOAD_LEN + (uint16)msg->point_n * CAR_MSG_POINT_BYTES);

    return car_comm_send_cmd(core, CAR_CMD_MSG, payload, payload_len);
}

uint8 car_comm_read_vel(car_comm_t *comm, tuple_f_t *vel)
{
    car_comm_core_t *core = car_comm_get_core(comm);

    if ((NULL == core) || (NULL == vel) || (0u == core->data.vel_valid))
    {
        return 1;
    }

    *vel = core->data.vel;
    return 0;
}

void car_comm_service_all(void)
{
    uint32 i;

    for (i = 0; i < s_car_comm_count; i++)
    {
        car_comm_service_one(s_car_comms[i]);
    }
}
