#include "pid.h"
#include "common.h"

void pid_init(pid_controller_t *ctrller, const float *data)
{
    ctrller->kp = data[0];
    ctrller->ki = data[1];
    ctrller->kd = data[2];
    ctrller->kp2 = data[3];

    ctrller->time_delta = (vuint8)(data[4]); // 单位为ms
    ctrller->run_flag = (vuint8)(data[5]);   // 控制器是否开启

    ctrller->err_limit_flag = (vuint8)(data[6]);
    ctrller->err_max = data[7];

    ctrller->integrate_limit_flag = (vuint8)(data[8]);
    ctrller->integrate_max = data[9];

    ctrller->integrate_separation_flag = (vuint8)(data[10]);
    ctrller->integrate_separation_err = data[11];

    ctrller->control_output_limit_flag = (vuint8)(data[12]);
    ctrller->control_output_max = data[13];

    ctrller->polarity = data[14];
}

void pid_init_bystruct(pid_controller_t *ctrller, const pid_controller_t *source)
{
    if (ctrller == NULL || source == NULL)
    {
        return;
    }

    // 直接复制结构体内容
    *ctrller = *source;
}

void pid_position_controller(pid_controller_t *ctrller)
{
    // 判断控制器是否开启
    if (!ctrller->run_flag)
    {
        return;
    }

    // dt计算
    float dt = 0;
    dt = (float)(ctrller->time_delta) / 1000.0f; // 转换为 s

    // 计算误差
    ctrller->last_err = ctrller->err;
    ctrller->err = ctrller->expect - ctrller->feedback;

    // 误差限幅
    if (ctrller->err_limit_flag)
    {
        CLAMP(ctrller->err, -ctrller->err_max, ctrller->err_max);
    }

    // 积分分离
    if (ctrller->integrate_separation_flag)
    {
        if (fabs(ctrller->err) <= ctrller->integrate_separation_err)
        {
            ctrller->integrate += ctrller->err * ctrller->ki * dt;
        }
    }
    else
    {
        ctrller->integrate += ctrller->err * ctrller->ki * dt;
    }

    // 积分限幅
    if (ctrller->integrate_limit_flag)
    {
        CLAMP(ctrller->integrate, -ctrller->integrate_max, ctrller->integrate_max);
    }

    // 微分计算
    ctrller->dis_err = ctrller->err - ctrller->last_err;

    // 输出计算
    ctrller->last_control_output = ctrller->control_output;
    ctrller->control_output = ctrller->kp * ctrller->err        // 比例项
                              + ctrller->integrate              // 积分项
                              + ctrller->kd * ctrller->dis_err; // 微分项

    // 输出限幅
    if (ctrller->control_output_limit_flag)
    {
        CLAMP(ctrller->control_output, -ctrller->control_output_max, ctrller->control_output_max);
    }

    // printf("%.2f, %.2f, %.2f, %.2f\r\n", ctrller->expect, ctrller->feedback, ctrller->err, ctrller->control_output);
    // 极性
    ctrller->control_output *= ctrller->polarity;

    return;
}

// 微分先行PID控制器
// 微分项作用于 反馈量（feedback） 而非误差；避免设定值突变引起的“微分冲击”
void pid_position_donmeas_controller(pid_controller_t *ctrller)
{
    // 带前馈的PID控制器
    if (!ctrller->run_flag)
    {
        return;
    }

    // dt计算
    float dt = 0;
    dt = (float)(ctrller->time_delta) / 1000.0f; // 转换为 s

    // 计算误差
    ctrller->last_err = ctrller->err;
    ctrller->err = ctrller->expect - ctrller->feedback;

    // 误差限幅
    if (ctrller->err_limit_flag)
    {
        CLAMP(ctrller->err, -ctrller->err_max, ctrller->err_max);
    }

    // 微分项， 对测量值微分
    ctrller->dis_err = -(ctrller->feedback - ctrller->last_feedback) / dt;

    // 积分分离
    if (ctrller->integrate_separation_flag)
    {
        if (fabs(ctrller->err) <= ctrller->integrate_separation_err)
        {
            ctrller->integrate += ctrller->err * ctrller->ki * dt;
        }
    }
    else
    {
        ctrller->integrate += ctrller->err * ctrller->ki * dt;
    }

    // 积分限幅
    if (ctrller->integrate_limit_flag)
    {
        CLAMP(ctrller->integrate, -ctrller->integrate_max, ctrller->integrate_max);
    }

    // 输出计算
    ctrller->last_control_output = ctrller->control_output;
    ctrller->control_output = ctrller->kp * ctrller->err        // 比例项
                              + ctrller->integrate              // 积分项
                                                                //   + ctrller->kd * ctrller->dis_err             // 可选微分项
                              + ctrller->kd * ctrller->dis_err; // 微分项（带滤波）

    // 输出限幅
    if (ctrller->control_output_limit_flag)
    {
        CLAMP(ctrller->control_output, -ctrller->control_output_max, ctrller->control_output_max);
    }

    // 极性
    ctrller->control_output *= ctrller->polarity;

    // 更新历史
    ctrller->last_feedback = ctrller->feedback;
}

// 微分前馈
// 微分项作用于 设定值（expect/reference） 的导数，作为前馈补偿；用于提升跟踪性能；
void pid_position_dfeedforward_controller(pid_controller_t *ctrller)
{
    // 判断控制器是否开启
    if (!ctrller->run_flag)
    {
        return;
    }

    // dt计算
    float dt = 0;
    dt = (float)(ctrller->time_delta) / 1000.0f; // 转换为 s

    // 计算误差
    ctrller->last_err = ctrller->err;
    ctrller->err = ctrller->expect - ctrller->feedback;

    // 误差限幅
    if (ctrller->err_limit_flag)
    {
        CLAMP(ctrller->err, -ctrller->err_max, ctrller->err_max);
    }

    // 积分分离
    if (ctrller->integrate_separation_flag)
    {
        if (fabs(ctrller->err) <= ctrller->integrate_separation_err)
        {
            ctrller->integrate += ctrller->err * ctrller->ki * dt;
        }
    }
    else
    {
        ctrller->integrate += ctrller->err * ctrller->ki * dt;
    }

    // 积分限幅
    if (ctrller->integrate_limit_flag)
    {
        CLAMP(ctrller->integrate, -ctrller->integrate_max, ctrller->integrate_max);
    }

    // 微分计算
    // 微分前馈：对 expect 微分
    float feedforward = 0.0f;
    if (dt > 0.0f)
    {
        float d_ref_dt = (ctrller->expect - ctrller->last_expect) / dt; // dr/dt
        feedforward = ctrller->kd_ff * d_ref_dt;
    }

    // 输出计算
    ctrller->last_control_output = ctrller->control_output;
    ctrller->control_output = ctrller->kp * ctrller->err // 比例项
                              + ctrller->integrate       // 积分项
                              + feedforward;             // 前馈微分

    // 输出限幅
    if (ctrller->control_output_limit_flag)
    {
        CLAMP(ctrller->control_output, -ctrller->control_output_max, ctrller->control_output_max);
    }

    // printf("expect: %.2f feedback: %.2f err: %.2f output: %.2f\r\n", ctrller->expect, ctrller->feedback, ctrller->err, ctrller->control_output);
    // 极性
    ctrller->control_output *= ctrller->polarity;

    // 由于feedback是由外部修改的，这里直接更新last_feedback
    ctrller->last_feedback = ctrller->feedback;
    return;
}