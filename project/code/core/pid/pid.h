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
    uint8 freeze;
} pid_t;

#ifdef __cplusplus
extern "C" {
#endif

void  pid_init(pid_t *pid, const pid_param_t *param);
void  pid_tune(pid_t *pid, float kp, float ki, float kd);
void  pid_reset(pid_t *pid);
float pid_calculate(pid_t *pid, float err, float d_err);
#define pid_run pid_calculate
void  pid_freeze(pid_t *pid);
void  pid_thaw(pid_t *pid);

#ifdef __cplusplus
}
#endif
