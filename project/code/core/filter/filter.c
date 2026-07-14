#include "filter.h"
#include "utils/phys_const.h"
#include <math.h>
#include <stddef.h>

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

/******************************************************************************
 * 二阶贝塞尔低通滤波器
 * Q = 1/√3 ≈ 0.5774, 群延迟最平坦, 阶跃响应零过冲
 ******************************************************************************/
void filter_be2_init(volatile filter_be2_t *filter, float sample_freq_hz, float cutoff_freq_hz)
{
    if (!filter) return;

    filter->x1 = 0; filter->x2 = 0;
    filter->y1 = 0; filter->y2 = 0;

    if (cutoff_freq_hz >= sample_freq_hz / 2.0f) {
        filter->b0 = 1.0f; filter->b1 = 0.0f; filter->b2 = 0.0f;
        filter->a1 = 0.0f; filter->a2 = 0.0f;
        return;
    }

    float omega = 2.0f * PI_F * cutoff_freq_hz / sample_freq_hz;
    float sn = sinf(omega);
    float cs = cosf(omega);

    /* 贝塞尔 Q = 1/√3 ≈ 0.57735 (vs 巴特沃斯 1/√2 ≈ 0.707) */
    float alpha = sn / (2.0f * 0.57735027f);
    float a0 = 1.0f + alpha;

    filter->b0 = (1.0f - cs) / 2.0f / a0;
    filter->b1 = (1.0f - cs) / a0;
    filter->b2 = (1.0f - cs) / 2.0f / a0;
    filter->a1 = -2.0f * cs / a0;
    filter->a2 = (1.0f - alpha) / a0;
}

float filter_be2_calc(volatile filter_be2_t *filter, float input)
{
    if (!filter) return input;

    float out = filter->b0 * input
              + filter->b1 * filter->x1
              + filter->b2 * filter->x2
              - filter->a1 * filter->y1
              - filter->a2 * filter->y2;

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

void filter_median_init(volatile filter_median_t *filter, uint8 size)
{
    if (!filter) return;

    if (size < 1) {
        size = 1;
    } else if (size > 8) {
        size = 8;
    }

    filter->size = size;
    filter->index = 0;
    filter->count = 0;

    for (uint8 i = 0; i < 8; i++) {
        filter->buffer[i] = 0.0f;
    }
}

float filter_median_calc(volatile filter_median_t *filter, float input)
{
    if (!filter || filter->size < 1) return input;

    // 存入新数据
    filter->buffer[filter->index] = input;
    filter->index = (filter->index + 1) % filter->size;
    if (filter->count < filter->size) {
        filter->count++;
    }

    // 拷贝并排序 (仅排序有效样本)
    float temp[8];
    uint8 n = filter->count;
    for (uint8 i = 0; i < n; i++) {
        temp[i] = filter->buffer[i];
    }

    // 冒泡排序
    for (uint8 i = 0; i < n - 1; i++) {
        for (uint8 j = 0; j < n - 1 - i; j++) {
            if (temp[j] > temp[j + 1]) {
                float t = temp[j];
                temp[j] = temp[j + 1];
                temp[j + 1] = t;
            }
        }
    }

    // 返回中值，偶数窗口取中间两数平均
    if ((n & 1) != 0) {
        return temp[n / 2];
    }

    return 0.5f * (temp[n / 2 - 1] + temp[n / 2]);
}

/******************************************************************************
 * 跟踪微分器 (Tracking Differentiator — Han Jingqing ADRC)
 *
 * fhan: 时间最优控制综合函数
 *   x1 = 位置误差, x2 = 当前速度, r = 加速度上限, h = 步长
 ******************************************************************************/
static float fhan(float x1, float x2, float r, float h) {
    float d  = r * h;
    float d0 = h * d;
    float y  = x1 + h * x2;
    float a0 = sqrtf(d * d + 8.0f * r * fabsf(y));
    float a;
    if (fabsf(y) > d0)
        a = x2 + (a0 - d) * 0.5f * (y > 0.0f ? 1.0f : -1.0f);
    else
        a = x2 + y / h;
    if (fabsf(a) > d)
        return -r * (a > 0.0f ? 1.0f : -1.0f);
    else
        return -r * a / d;
}

void filter_td_init(filter_td_t *td, float r, float h, float h0) {
    if (!td) return;
    td->r  = r;
    td->h  = h;
    td->h0 = h0;
    td->x1 = 0.0f;
    td->x2 = 0.0f;
}

float filter_td_calc(filter_td_t *td, float input) {
    if (!td) return input;
    float u  = fhan(td->x1 - input, td->x2, td->r, td->h0);
    td->x1  += td->h * td->x2;
    td->x2  += td->h * u;
    return td->x1;
}

float filter_td_get_vel(filter_td_t *td) {
    return td ? td->x2 : 0.0f;
}