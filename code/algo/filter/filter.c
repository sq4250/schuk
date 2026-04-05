#include "filter.h"
#include "phys_const.h"
#include <math.h>
#include <stddef.h>

static float filter_clamp_unit(float value)
{
    if (value < 0.0f)
    {
        return 0.0f;
    }

    if (value > 1.0f)
    {
        return 1.0f;
    }

    return value;
}

/******************************************************************************
 * 一阶低通滤波器
 ******************************************************************************/
void filter_lp1_init(volatile filter_lp1_t *filter, float alpha)
{
    if (filter)
    {
        filter->alpha = alpha;
        filter->last_out = 0.0f;
    }
}

float filter_lp1_calc(volatile filter_lp1_t *filter, float input)
{
    if (!filter) return input;

    // 公式: y(n) = a * x(n) + (1 - a) * y(n-1)
    filter->last_out = filter->alpha * input + (1.0f - filter->alpha) * filter->last_out;

    return filter->last_out;
}

/******************************************************************************
 * 一阶互补滤波器
 ******************************************************************************/
void filter_cf1_init(volatile filter_cf1_t *filter, float alpha)
{
    if (filter)
    {
        filter->alpha = filter_clamp_unit(alpha);
        filter->last_out = 0.0f;
    }
}

float filter_cf1_calc(volatile filter_cf1_t *filter, float predict_input, float measure_input)
{
    if (!filter) return measure_input;

    // 公式: y(n) = a * predict(n) + (1 - a) * measure(n)
    filter->last_out = filter->alpha * predict_input + (1.0f - filter->alpha) * measure_input;

    return filter->last_out;
}

/******************************************************************************
 * 二阶巴特沃斯低通滤波器
 * 使用双线性变换设计
 ******************************************************************************/
void filter_bw2_init(volatile filter_bw2_t *filter, float sample_freq_hz, float cutoff_freq_hz)
{
    if (!filter) return;
    
    // 清除历史状态
    filter->x1 = 0;
    filter->x2 = 0;
    filter->y1 = 0;
    filter->y2 = 0;

    // 防止截止频率大于奈奎斯特频率
    if (cutoff_freq_hz >= sample_freq_hz / 2.0f)
    {
        // 设为全通滤波器
        filter->b0 = 1.0f; filter->b1 = 0.0f; filter->b2 = 0.0f;
        filter->a1 = 0.0f; filter->a2 = 0.0f;
        return;
    }

    // 计算预变形截止频率系数
    float omega = 2.0f * PI_F * cutoff_freq_hz / sample_freq_hz;
    float sn = sinf(omega);
    float cs = cosf(omega);
    
    // 2阶巴特沃斯 Q系数 = 1/sqrt(2) ≈ 0.707
    float alpha = sn / (2.0f * 0.70710678f);
    float a0 = 1.0f + alpha;

    // 计算双折线变换法（Bilinear Transform）的 IIR 参数
    filter->b0 = (1.0f - cs) / 2.0f / a0;
    filter->b1 = (1.0f - cs) / a0;
    filter->b2 = (1.0f - cs) / 2.0f / a0;
    filter->a1 = -2.0f * cs / a0;
    filter->a2 = (1.0f - alpha) / a0;
}

float filter_bw2_calc(volatile filter_bw2_t *filter, float input)
{
    if (!filter) return input;

    // 差分方程：
    // y(n) = b0*x(n) + b1*x(n-1) + b2*x(n-2) - a1*y(n-1) - a2*y(n-2)
    float out = filter->b0 * input 
              + filter->b1 * filter->x1 
              + filter->b2 * filter->x2 
              - filter->a1 * filter->y1 
              - filter->a2 * filter->y2;

    // 移位状态
    filter->x2 = filter->x1;
    filter->x1 = input;
    filter->y2 = filter->y1;
    filter->y1 = out;

    return out;
}

void filter_ab_init(volatile filter_ab_t *filter, float alpha, float beta, float dt) {
    filter->alpha = alpha;
    filter->beta = beta;
    filter->dt = dt;
    filter->pos = 0.0f;
    filter->vel = 0.0f;
}

/**
 * @brief Alpha-Beta 滤波计算
 */
float filter_ab_calc(volatile filter_ab_t *filter, float input) {
    // 1. 预测当前时刻的状态 (基于上一时刻的位置和速度)
    float pred_pos = filter->pos + (filter->vel * filter->dt);
    
    // 2. 计算残差 (测量值与预测值之差)
    float residual = input - pred_pos;
    
    // 3. 修正状态
    // 更新位置估计
    filter->pos = pred_pos + (filter->alpha * residual);
    // 更新速度估计 (注意 beta 作用在残差/dt 上)
    filter->vel = filter->vel + (filter->beta * residual / filter->dt);
    
    return filter->pos;
}

/**
 * @brief 获取当前估计的速度
 */
float filter_ab_get_vel(volatile filter_ab_t *filter) {
    return filter->vel;
}