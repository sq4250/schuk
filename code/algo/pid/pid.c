#include "pid.h"
#include "utils.h" // 引入 utils.h 以使用 CLAMP 等宏
#include <math.h>
#include <stddef.h>
#include <string.h>

void pid_init(volatile pid_t *pid, const pid_param_t *param)
{
    if (pid == NULL)
        return;

    if (param != NULL)
    {
        // 直接按值拷贝参数到pid对象的内部，生命周期安全隔离
        pid->param = *param;
    }
    else
    {
        pid_param_t zero_param;
        memset(&zero_param, 0, sizeof(pid_param_t));
        pid->param = zero_param;
    }

    pid_reset(pid); // 复位运行状态
}

void pid_tune(volatile pid_t *pid, float kp, float ki, float kd)
{
    if (pid == NULL)
        return;
    pid->param.kp = kp;
    pid->param.ki = ki;
    pid->param.kd = kd;
}

void pid_set_limits(volatile pid_t *pid, float output_max, float integrate_max, float err_max)
{
    float output_abs;
    float integrate_abs;
    float err_abs;

    if (pid == NULL)
        return;

    output_abs = fabsf(output_max);
    integrate_abs = fabsf(integrate_max);
    err_abs = fabsf(err_max);

    pid->param.output_max = output_abs;
    pid->param.integrate_max = integrate_abs;
    pid->param.err_max = err_abs;

    pid->param.output_limit_flag = (output_abs > 0.0f) ? 1U : 0U;
    pid->param.integrate_limit_flag = (integrate_abs > 0.0f) ? 1U : 0U;
    pid->param.err_limit_flag = (err_abs > 0.0f) ? 1U : 0U;
}

void pid_reset(volatile pid_t *pid)
{
    if (pid == NULL)
        return;

    // 清零各种状态变量和中间输出，不影响参数
    pid->error = 0.0f;
    pid->last_error = 0.0f;
    pid->pre_last_error = 0.0f;
    pid->integrate = 0.0f;

    pid->p_out = 0.0f;
    pid->i_out = 0.0f;
    pid->d_out = 0.0f;

    pid->output = 0.0f;
    pid->last_output = 0.0f;
}

float pid_calculate(volatile pid_t *pid, float err, float d_err)
{
    if (pid == NULL)
        return 0.0f;

    volatile pid_param_t *cfg = &pid->param; // 获取内部控制参数

    if (!cfg->loop_enabled)
    {
        pid_reset(pid);
        return 0.0f;
    }

    // 计算实际用于微分积分的时间差(s)
    // 既然已经在内部做了解耦，积分的 dt 其实就是 cfg->period (转化为秒)
    float dt = (float)(cfg->period > 0 ? cfg->period : 1) * 0.001f;

    pid->error = err;

    // 误差限幅 (如有设定标志位)
    if (cfg->err_limit_flag)
    {
        CLAMP(pid->error, -cfg->err_max, cfg->err_max);
    }

    // P项
    pid->p_out = cfg->kp * pid->error;

    // I项
    // 带有抗积分饱和(积分分离)逻辑
    if (cfg->integrate_flag && (!cfg->integrate_separation_flag || fabs(pid->error) <= cfg->integrate_separation_err))
    {
        // 积分项 = dt * err * ki
        pid->integrate += pid->error * cfg->ki * dt;

        if (cfg->integrate_limit_flag)
        {
            // 积分限幅器
            CLAMP(pid->integrate, -cfg->integrate_max, cfg->integrate_max);
        }
    }
    pid->i_out = pid->integrate;

    // D项
    // 因为外界可能传入经过低通等滤波器处理好的 d_err
    pid->d_out = cfg->kd * d_err / dt; // 注意这里除以 dt 转换为微分项

    // 总输出
    pid->output = pid->p_out + pid->i_out + pid->d_out;

    // 输出限幅
    if (cfg->output_limit_flag)
    {
        CLAMP(pid->output, -cfg->output_max, cfg->output_max);
    }

    // 更新历史状态留存
    pid->last_error = pid->error;
    pid->last_output = pid->output;

    // 根据配置施加最终极性 (可能是 1 或 -1，即正反作用方向控制)
    return pid->output * cfg->polarity;
}

void pid_anti_windup(volatile pid_t *pid)
{
    float output_abs;
    float limit;

    if ((pid == NULL) || (!pid->param.output_limit_flag))
    {
        return;
    }

    output_abs = fabsf(pid->output);
    limit = pid->param.output_max;
    pid->param.integrate_flag = (output_abs < limit * 0.99f) ? 1U : 0U;
}
