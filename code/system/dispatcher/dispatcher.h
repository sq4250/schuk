#ifndef _SYSTEM_DISPATCHER_DISPATCHER_H_
#define _SYSTEM_DISPATCHER_DISPATCHER_H_

#include "stdbool.h"
#include "stdint.h"

typedef enum
{
    PID_ID_PITCH_ANGLE = 0,
    PID_ID_PITCH_GYRO,
    PID_ID_ROLL_ANGLE,
    PID_ID_ROLL_GYRO,
    PID_ID_TURN_ANGLE,
    PID_ID_TURN_GYRO,
    PID_ID_HEIGHT,
    PID_ID_HEIGHT_VELOCITY,
    PID_ID_PITCH_SPEED,
    PID_ID_ROLL_SPEED,
    PID_ID_PITCH_POSITION,
    PID_ID_ROLL_POSITION,
} pid_id_t;

typedef struct
{
    pid_id_t id;
    float p;
    float i;
    float d;

    float output_max;
    float integrate_max;
    float integrate_separation_err;
    float err_max;

    uint8_t output_limit_flag;
    uint8_t integrate_limit_flag;
    uint8_t integrate_separation_flag;
    uint8_t err_limit_flag;
    uint8_t loop_enabled;

    float polarity;
    int32_t period;
} pid_cmd_t;

typedef struct
{
    uint8_t motor_enabled;
} sys_cmd_t;

typedef struct
{
    float roll_bias;
    float pitch_bias;
    float yaw_bias;
} attitude_bias_cmd_t;

typedef struct
{
    float target_height;
} height_cmd_t;

typedef struct
{
    float hover_duty;
} pilot_cmd_t;

typedef struct
{
    uint8_t publish_enable;
} car_comm_ctrl_cmd_t;

bool dispatcher_set_pid(const pid_cmd_t *pid);
bool dispatcher_set_sys_cmd(const sys_cmd_t *cmd);
bool dispatcher_set_attitude_bias(const attitude_bias_cmd_t *cmd);
bool dispatcher_set_height(const height_cmd_t *cmd);
bool dispatcher_set_pilot(const pilot_cmd_t *cmd);
bool dispatcher_set_car_comm_ctrl(const car_comm_ctrl_cmd_t *cmd);

#endif // _SYSTEM_DISPATCHER_DISPATCHER_H_
