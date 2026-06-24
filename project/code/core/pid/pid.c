#include "pid.h"
#include <stddef.h>
#include <string.h>

void pid_init(pid_t *pid, const pid_param_t *param)
{
    if (!pid) return;

    if (param) {
        pid->param = *param;
    } else {
        pid_param_t zero = {0};
        pid->param = zero;
    }
    pid_reset(pid);
}

void pid_tune(pid_t *pid, float kp, float ki, float kd)
{
    if (!pid) return;
    pid->param.kp = kp;
    pid->param.ki = ki;
    pid->param.kd = kd;
}

void pid_reset(pid_t *pid)
{
    if (!pid) return;

    pid->error      = 0.0f;
    pid->last_error = 0.0f;
    pid->integrate  = 0.0f;
    pid->p_out      = 0.0f;
    pid->i_out      = 0.0f;
    pid->d_out      = 0.0f;
    pid->output     = 0.0f;
    pid->freeze     = 0;
}

float pid_calculate(pid_t *pid, float err, float d_err)
{
    if (!pid) return 0.0f;

    float dt = (float)(pid->param.period > 0 ? pid->param.period : 1) * 0.001f;

    pid->error = err;

    /* P */
    pid->p_out = pid->param.kp * err;

    /* I — freeze 时停止累加 */
    if (!pid->freeze) {
        pid->integrate += err * pid->param.ki * dt;
    }
    pid->i_out = pid->integrate;

    /* D */
    pid->d_out = pid->param.kd * d_err / dt;

    /* 总输出 */
    pid->output = pid->p_out + pid->i_out + pid->d_out;
    pid->last_error = err;

    return pid->output;
}

void pid_freeze(pid_t *pid)
{
    if (pid) pid->freeze = 1;
}

void pid_thaw(pid_t *pid)
{
    if (pid) pid->freeze = 0;
}
