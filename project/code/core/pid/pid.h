#ifndef _ALGO_PID_H_
#define _ALGO_PID_H_

#include "zf_common_typedef.h"

/* ── PID 参数（初始化时设置）── */
typedef struct {
    float kp, ki, kd;
    int32 period;           /* 执行周期 (ms) */
} pid_param_t;

/* ── PID 运行时状态 ── */
typedef struct {
    pid_param_t param;

    float error;
    float last_error;
    float integrate;

    float p_out, i_out, d_out;   /* 各项输出，便于调试 */
    float output;

    uint8 freeze;                /* 1 = 冻结积分累加 */
} pid_t;

#ifdef __cplusplus
extern "C" {
#endif

void  pid_init(pid_t *pid, const pid_param_t *param);
void  pid_tune(pid_t *pid, float kp, float ki, float kd);
void  pid_reset(pid_t *pid);
float pid_calculate(pid_t *pid, float err, float d_err);

/* ── 抗积分饱和：上层检测到输出饱和时 freeze，恢复正常时 thaw ── */
void  pid_freeze(pid_t *pid);
void  pid_thaw(pid_t *pid);

#ifdef __cplusplus
}
#endif

#endif
