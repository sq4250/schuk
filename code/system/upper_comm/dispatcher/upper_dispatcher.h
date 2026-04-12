#ifndef _SYSTEM_UPPER_DISPATCHER_H_
#define _SYSTEM_UPPER_DISPATCHER_H_

#include "zf_common_typedef.h"

typedef enum
{
    UPPER_PID_ID_PITCH_ANGLE = 0,
    UPPER_PID_ID_PITCH_GYRO,
    UPPER_PID_ID_ROLL_ANGLE,
    UPPER_PID_ID_ROLL_GYRO,
    UPPER_PID_ID_TURN_ANGLE,
    UPPER_PID_ID_TURN_GYRO,
    UPPER_PID_ID_HEIGHT,
    UPPER_PID_ID_HEIGHT_VELOCITY,
    UPPER_PID_ID_PITCH_SPEED,
    UPPER_PID_ID_ROLL_SPEED,
    UPPER_PID_ID_PITCH_POSITION,
    UPPER_PID_ID_ROLL_POSITION,
} upper_pid_id_t;

typedef struct
{
    upper_pid_id_t id;
    float p;
    float i;
    float d;

    float output_max;
    float integrate_max;
    float integrate_separation_err;
    float err_max;

    uint8 output_limit_flag;
    uint8 integrate_limit_flag;
    uint8 integrate_separation_flag;
    uint8 err_limit_flag;
    uint8 loop_enabled;

    float polarity;
    int32 period;
} upper_pid_cmd_t;

typedef struct
{
    uint8 motor_enabled;
} upper_sys_cmd_t;

typedef struct
{
    float roll_bias;
    float pitch_bias;
    float yaw_bias;
} upper_attitude_bias_cmd_t;

typedef struct
{
    float target_height;
} upper_height_cmd_t;

typedef struct
{
    float hover_duty;
} upper_pilot_cmd_t;

typedef struct
{
    uint8 publish_enable;
} upper_car_comm_ctrl_cmd_t;

uint8 upper_dispatcher_set_pid(const upper_pid_cmd_t *pid);
uint8 upper_dispatcher_set_sys_cmd(const upper_sys_cmd_t *cmd);
uint8 upper_dispatcher_set_attitude_bias(const upper_attitude_bias_cmd_t *cmd);
uint8 upper_dispatcher_set_height(const upper_height_cmd_t *cmd);
uint8 upper_dispatcher_set_pilot(const upper_pilot_cmd_t *cmd);
uint8 upper_dispatcher_set_car_comm_ctrl(const upper_car_comm_ctrl_cmd_t *cmd);

#endif
