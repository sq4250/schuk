#include "upper_dispatcher.h"

#include "balance.h"
#include "device_manager.h"
#include "motor.h"
#include "state.h"
#include "turn.h"
#include "height.h"
#include "pilot.h"
#include "attitude.h"
#include "rotate_comp.h"
#include "debug_log.h"

static void upper_dispatcher_motors_set(int32 duty)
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

static uint8 upper_dispatcher_sys_cmd_valid(const upper_sys_cmd_t *cmd)
{
    if (cmd == NULL)
    {
        return 0;
    }

    return (uint8)((cmd->motor_enabled == 0U) || (cmd->motor_enabled == 1U));
}

static volatile pid_param_t *upper_dispatcher_pid_get(upper_pid_id_t id)
{
    switch (id)
    {
    case UPPER_PID_ID_PITCH_ANGLE: return balance_get_pitch_angle_pid();
    case UPPER_PID_ID_PITCH_GYRO:  return balance_get_pitch_gyro_pid();
    case UPPER_PID_ID_ROLL_ANGLE:  return balance_get_roll_angle_pid();
    case UPPER_PID_ID_ROLL_GYRO:   return balance_get_roll_gyro_pid();
    case UPPER_PID_ID_PITCH_SPEED: return balance_get_pitch_speed_pid();
    case UPPER_PID_ID_ROLL_SPEED:  return balance_get_roll_speed_pid();
    case UPPER_PID_ID_PITCH_POSITION: return balance_get_pitch_position_pid();
    case UPPER_PID_ID_ROLL_POSITION: return balance_get_roll_position_pid();
    case UPPER_PID_ID_TURN_ANGLE:  return turn_get_angle_pid();
    case UPPER_PID_ID_TURN_GYRO:   return turn_get_gyro_pid();
    case UPPER_PID_ID_HEIGHT:      return height_get_height_pid();
    case UPPER_PID_ID_HEIGHT_VELOCITY: return height_get_velocity_pid();
    default:                       return NULL;
    }
}

#if RECEIVER_DEBUG_LOG
static const char *upper_dispatcher_pid_name(upper_pid_id_t id)
{
    switch (id)
    {
    case UPPER_PID_ID_PITCH_ANGLE: return "pitch_angle";
    case UPPER_PID_ID_PITCH_GYRO:  return "pitch_gyro";
    case UPPER_PID_ID_ROLL_ANGLE:  return "roll_angle";
    case UPPER_PID_ID_ROLL_GYRO:   return "roll_gyro";
    case UPPER_PID_ID_PITCH_SPEED: return "pitch_speed";
    case UPPER_PID_ID_ROLL_SPEED:  return "roll_speed";
    case UPPER_PID_ID_PITCH_POSITION: return "pitch_position";
    case UPPER_PID_ID_ROLL_POSITION: return "roll_position";
    case UPPER_PID_ID_TURN_ANGLE:  return "turn_angle";
    case UPPER_PID_ID_TURN_GYRO:   return "turn_gyro";
    case UPPER_PID_ID_HEIGHT:      return "height";
    case UPPER_PID_ID_HEIGHT_VELOCITY: return "height_velocity";
    default:                       return "unknown";
    }
}
#endif

uint8 upper_dispatcher_set_pid(const upper_pid_cmd_t *pid)
{
    volatile pid_param_t *cfg;

    if (pid == NULL)
    {
        return 0;
    }

    cfg = upper_dispatcher_pid_get(pid->id);
    if (cfg == NULL)
    {
        return 0;
    }

    cfg->kp = pid->p;
    cfg->ki = pid->i;
    cfg->kd = pid->d;
    cfg->output_max = pid->output_max;
    cfg->integrate_max = pid->integrate_max;
    cfg->integrate_separation_err = pid->integrate_separation_err;
    cfg->err_max = pid->err_max;
    cfg->output_limit_flag = pid->output_limit_flag;
    cfg->integrate_limit_flag = pid->integrate_limit_flag;
    cfg->integrate_separation_flag = pid->integrate_separation_flag;
    cfg->err_limit_flag = pid->err_limit_flag;
    cfg->loop_enabled = (pid->loop_enabled != 0U) ? 1U : 0U;
    cfg->polarity = pid->polarity;
    cfg->period = pid->period;

    DEBUG_LOG_APPLY("pid %s kp=%.3f ki=%.3f kd=%.3f out=%.3f int=%.3f sep=%.3f err=%.3f flags=[%u,%u,%u,%u] en=%u pol=%.1f period=%ld",
                    upper_dispatcher_pid_name(pid->id),
                    cfg->kp,
                    cfg->ki,
                    cfg->kd,
                    cfg->output_max,
                    cfg->integrate_max,
                    cfg->integrate_separation_err,
                    cfg->err_max,
                    (unsigned int)cfg->output_limit_flag,
                    (unsigned int)cfg->integrate_limit_flag,
                    (unsigned int)cfg->integrate_separation_flag,
                    (unsigned int)cfg->err_limit_flag,
                    (unsigned int)cfg->loop_enabled,
                    cfg->polarity,
                    (long)cfg->period);

    return 1;
}

uint8 upper_dispatcher_set_sys_cmd(const upper_sys_cmd_t *cmd)
{
    if (!upper_dispatcher_sys_cmd_valid(cmd))
    {
        return 0;
    }

    state_set_flag((cmd->motor_enabled != 0U) ? 1U : 0U);

    if (!cmd->motor_enabled)
    {
        upper_dispatcher_motors_set(0);
    }

    DEBUG_LOG_APPLY("sys motor_enabled=%u", (unsigned int)cmd->motor_enabled);
    return 1;
}

uint8 upper_dispatcher_set_attitude_bias(const upper_attitude_bias_cmd_t *cmd)
{
    if (cmd == NULL)
    {
        return 0;
    }

    attitude_set_angle_bias(cmd->roll_bias, cmd->pitch_bias, cmd->yaw_bias);

    DEBUG_LOG_APPLY("att_bias roll=%.3f pitch=%.3f yaw=%.3f",
                    cmd->roll_bias,
                    cmd->pitch_bias,
                    cmd->yaw_bias);

    return 1;
}

uint8 upper_dispatcher_set_height(const upper_height_cmd_t *cmd)
{
    if (cmd == NULL)
    {
        return 0;
    }

    height_set_target(cmd->target_height);

    DEBUG_LOG_APPLY("height target=%.1f mm", cmd->target_height);
    return 1;
}

uint8 upper_dispatcher_set_pilot(const upper_pilot_cmd_t *cmd)
{
    if ((cmd == NULL) || (cmd->hover_duty < 0.0f))
    {
        return 0;
    }

    pilot_set_hover_duty(cmd->hover_duty);
    DEBUG_LOG_APPLY("pilot hover_duty=%.1f", pilot_get_hover_duty());

    return 1;
}

uint8 upper_dispatcher_set_car_comm_ctrl(const upper_car_comm_ctrl_cmd_t *cmd)
{
    if (cmd == NULL)
    {
        return 0;
    }

    rotate_comp_set_publish_enable(cmd->publish_enable);
    DEBUG_LOG_APPLY("car_comm publish_enable=%u", (unsigned int)(cmd->publish_enable != 0U));
    return 1;
}
