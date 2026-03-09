#include "dispatcher.h"
#include "balance.h"
#include "turn.h"
#include "device_manager.h"
#include "motor.h"
#include "state.h"

static void dispatcher_handle_motor(int32 duty)
{
    const device_id_t motor_ids[] = {
        DEVICE_MOTOR_LF,
        DEVICE_MOTOR_LB,
        DEVICE_MOTOR_RF,
        DEVICE_MOTOR_RB,
    };

    uint32 i;
    for (i = 0; i < (uint32)(sizeof(motor_ids) / sizeof(motor_ids[0])); i++)
    {
        device_handle_t *handle = device_get(motor_ids[i]);
        if (handle && handle->device)
        {
            motor_set_duty((motor_obj_t *)handle->device, duty);
        }
    }
}

void dispatcher_apply_pid(const rte_pid_tune_t *pid)
{
    if (pid == NULL)
    {
        return;
    }

    switch (pid->id)
    {
    case PID_ID_PITCH_ANGLE:
        balance_set_pitch_angle_pid(pid->p, pid->i, pid->d);
        break;
    case PID_ID_PITCH_GYRO:
        balance_set_pitch_gyro_pid(pid->p, pid->i, pid->d);
        break;
    case PID_ID_ROLL_ANGLE:
        balance_set_roll_angle_pid(pid->p, pid->i, pid->d);
        break;
    case PID_ID_ROLL_GYRO:
        balance_set_roll_gyro_pid(pid->p, pid->i, pid->d);
        break;
    case PID_ID_TURN_ANGLE:
        turn_set_angle_pid(pid->p, pid->i, pid->d);
        break;
    case PID_ID_TURN_GYRO:
        turn_set_gyro_pid(pid->p, pid->i, pid->d);
        break;
    default:
        break;
    }
}

void dispatcher_apply_sys_cmd(const rte_sys_cmd_t *cmd)
{
    if (cmd == NULL)
    {
        return;
    }

    if (cmd->motor_enabled)
    {
        state_set_flag(1);
    }
    else
    {
        state_set_flag(0);
        dispatcher_handle_motor(0);
    }
}

void dispatcher_poll_rte(void)
{
    rte_pid_tune_t pid;
    rte_sys_cmd_t cmd;

    if (rte_read_pid_tune(&pid))
    {
        dispatcher_apply_pid(&pid);
    }

    if (rte_read_sys_cmd(&cmd))
    {
        dispatcher_apply_sys_cmd(&cmd);
    }
}
