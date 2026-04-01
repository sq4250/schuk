#ifndef _ZVEL_ESTI_H_
#define _ZVEL_ESTI_H_

#include "filter.h"
#include "zf_common_typedef.h"
#include "device_manager.h"

typedef struct
{
    float position;
    float velocity;
    float accel_bias;
    float P[3][3];

    float accel_vel;
    float tof_vel;

    float process_noise_vel;
    float process_noise_bias;
    float measure_noise_tof;
    float init_gravity;
    uint16 accel_period;
    uint16 tof_period;
    uint32 last_tof_seq;
    uint8 tof_vel_valid;

    filter_bw2_t tof_pos_bw2;
    float last_tof_position;

    float offset_x;
    float offset_y;
    float offset_z;
    
    device_handle_t* tof_device;
} zvel_esti_t;

void zvel_esti_init(float process_noise_vel,
                    float process_noise_bias,
                    float measure_noise_tof,
                    uint16 accel_period,
                    uint16 tof_period);
void zvel_esti_process(void);
void zvel_esti_update(void);
float zvel_esti_read_position(void);
float zvel_esti_read(void);
float zvel_esti_read_accel(void);
float zvel_esti_read_tof(void);
float zvel_esti_read_bias(void);

#endif
