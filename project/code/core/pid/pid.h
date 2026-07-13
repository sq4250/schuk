#pragma once

#include "zf_common_typedef.h"

typedef struct {
    float kp, ki, kd;
    int32 period;
} pid_param_t;

typedef struct {
    pid_param_t param;
    float error, last_error, integrate;
    float p_out, i_out, d_out;
    float output;
    float i_limit;   /* I 项输出限幅, 0=不限 */
    uint8 freeze;
} pid_t;

#ifdef __cplusplus
extern "C" {
#endif

void  pid_init(pid_t *pid, const pid_param_t *param);
void  pid_tune(pid_t *pid, float kp, float ki, float kd);
void  pid_set_i_limit(pid_t *pid, float limit);
void  pid_reset(pid_t *pid);
float pid_run(pid_t *pid, float err, float d_err);
void  pid_freeze(pid_t *pid);
void  pid_thaw(pid_t *pid);

#ifdef __cplusplus
}
#endif
