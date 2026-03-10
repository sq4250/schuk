#include "dispatcher.h"
#include "balance.h"
#include "device_manager.h"
#include "motor.h"
#include "state.h"
#include "turn.h"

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

static bool dispatcher_validate_sys_cmd(const rte_sys_cmd_t *cmd)
{
    if (cmd == NULL)
    {
        return false;
    }

    return (cmd->motor_enabled == 0U) || (cmd->motor_enabled == 1U);
}

bool dispatcher_set_pid(const rte_pid_tune_t *pid)
{
    pid_param_t param;

    if (pid == NULL)
    {
        return false;
    }

    switch (pid->id)
    {
    case PID_ID_PITCH_ANGLE: param = *balance_get_pitch_angle_pid(); break;
    case PID_ID_PITCH_GYRO:  param = *balance_get_pitch_gyro_pid(); break;
    case PID_ID_ROLL_ANGLE:  param = *balance_get_roll_angle_pid(); break;
    case PID_ID_ROLL_GYRO:   param = *balance_get_roll_gyro_pid();  break;
    case PID_ID_TURN_ANGLE:  param = *turn_get_angle_pid();         break;
    case PID_ID_TURN_GYRO:   param = *turn_get_gyro_pid();          break;
    default: return false;
    }

    param.kp = pid->p;
    param.ki = pid->i;
    param.kd = pid->d;
    param.output_max = pid->output_max;
    param.integrate_max = pid->integrate_max;
    param.integrate_separation_err = pid->integrate_separation_err;
    param.err_max = pid->err_max;
    param.output_limit_flag = pid->output_limit_flag;
    param.integrate_limit_flag = pid->integrate_limit_flag;
    param.integrate_separation_flag = pid->integrate_separation_flag;
    param.err_limit_flag = pid->err_limit_flag;
    param.polarity = pid->polarity;
    param.period = pid->period;

    switch (pid->id)
    {
    case PID_ID_PITCH_ANGLE:
        balance_set_pitch_angle_pid(&param);
        break;
    case PID_ID_PITCH_GYRO:
        balance_set_pitch_gyro_pid(&param);
        break;
    case PID_ID_ROLL_ANGLE:
        balance_set_roll_angle_pid(&param);
        break;
    case PID_ID_ROLL_GYRO:
        balance_set_roll_gyro_pid(&param);
        break;
    case PID_ID_TURN_ANGLE:
        turn_set_angle_pid(&param);
        break;
    case PID_ID_TURN_GYRO:
        turn_set_gyro_pid(&param);
        break;
    default:
        return false;
    }

    return true;
}

bool dispatcher_set_sys_cmd(const rte_sys_cmd_t *cmd)
{
    if (!dispatcher_validate_sys_cmd(cmd))
    {
        return false;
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

    return true;
}
