#ifndef _SYSTEM_CAR_COMM_H_
#define _SYSTEM_CAR_COMM_H_

#include "zf_common_typedef.h"
#include "data_link.h"
#include "common.h"

#define CAR_MSG_POINT_MAX    (5)

typedef struct
{
    tuple_f_t pos;
    tuple_f_t dir;
    uint8 point_n;
    tuple_f_t points[CAR_MSG_POINT_MAX];
} car_msg_t;

typedef struct
{
    void *core;
} car_comm_t;

#ifdef __cplusplus
extern "C"
{
#endif

// uint8 car_comm_init(car_comm_t *comm, data_link_t *link);
uint8 car_comm_init(car_comm_t *comm);
car_comm_t *car_comm_get_default(void);
uint32 car_comm_send_msg(car_comm_t *comm, const car_msg_t *msg);
uint8 car_comm_read_vel(car_comm_t *comm, tuple_f_t *vel);
void car_comm_service_all(void);

#ifdef __cplusplus
}
#endif

#endif
