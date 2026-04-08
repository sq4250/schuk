#ifndef _ZVEL_ESTI_H_
#define _ZVEL_ESTI_H_

#include "filter.h"
#include "zf_common_typedef.h"
#include "device_manager.h"

#define Y_LIMIT 35.0f    // 位置残差的限制，单位：mm，过大可能是异常数据，这个地方需要看图像调整
#define LOCK_TIMES 20     // 锁定次数，残差过大禁止更新次数，处理tof看到脏东西的情况
#define LOCK_UPDATE_ALPHA 0.8f // 锁定状态下位置更新的权重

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
    
    float offset_x;
    float offset_y;
    float offset_z;

    filter_bw2_t accel_bw2;
    filter_bw2_t tof_pos_bw2;
    filter_bw2_t output_vel_bw2;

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
