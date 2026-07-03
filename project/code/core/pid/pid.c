#include "pid.h"
#include <stddef.h>

void pid_init(pid_t *pid, const pid_param_t *param) {
    if (!pid) return;
    pid->param = param ? *param : (pid_param_t){0};
    pid_reset(pid);
}

void pid_tune(pid_t *pid, float kp, float ki, float kd) {
    if (!pid) return;
    pid->param.kp = kp;
    pid->param.ki = ki;
    pid->param.kd = kd;
}

void pid_reset(pid_t *pid) {
    if (!pid) return;
    pid->error = pid->last_error = 0.0f;
    pid->integrate = pid->p_out = pid->i_out = pid->d_out = pid->output = 0.0f;
    pid->freeze = 0;
}

float pid_run(pid_t *pid, float err, float d_err) {
    if (!pid) return 0.0f;

    float dt = (float)(pid->param.period > 0 ? pid->param.period : 1) * 0.001f;

    pid->error = err;
    pid->p_out = pid->param.kp * err;

    if (!pid->freeze) {
        pid->integrate += err * pid->param.ki * dt;
    }
    pid->i_out = pid->integrate;

    pid->d_out = pid->param.kd * d_err / dt;
    pid->output = pid->p_out + pid->i_out + pid->d_out;

    pid->last_error = err;
    return pid->output;
}

void pid_freeze(pid_t *pid) { if (pid) pid->freeze = 1; }
void pid_thaw(pid_t *pid)  { if (pid) pid->freeze = 0; }
