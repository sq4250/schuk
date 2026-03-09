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

static void dispatcher_apply_pid_to_param(pid_param_t *param, const rte_pid_tune_t *tune) {
    param->kp = tune->p;
    param->ki = tune->i;
    param->kd = tune->d;
    param->output_max = tune->output_max;
    param->integrate_max = tune->integrate_max;
    param->integrate_separation_err = tune->integrate_separation_err;
    param->err_max = tune->err_max;
    param->output_limit_flag = tune->output_limit_flag;
    param->integrate_limit_flag = tune->integrate_limit_flag;
    param->integrate_separation_flag = tune->integrate_separation_flag;
    param->err_limit_flag = tune->err_limit_flag;
    param->polarity = tune->polarity;
}

void dispatcher_apply_pid(const rte_pid_tune_t *pid)
{
    if (pid == NULL)
    {
        return;
    }

    pid_param_t *target_param = NULL;
    switch (pid->id)
    {
    case PID_ID_PITCH_ANGLE: target_param = balance_get_pitch_angle_param(); break;
    case PID_ID_PITCH_GYRO: target_param = balance_get_pitch_gyro_param(); break;
    case PID_ID_ROLL_ANGLE: target_param = balance_get_roll_angle_param(); break;
    case PID_ID_ROLL_GYRO: target_param = balance_get_roll_gyro_param(); break;
    case PID_ID_TURN_ANGLE: target_param = turn_get_angle_param(); break;
    case PID_ID_TURN_GYRO: target_param = turn_get_gyro_param(); break;
    default: return;
    }
    
    if (target_param) {
        dispatcher_apply_pid_to_param(target_param, pid);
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
