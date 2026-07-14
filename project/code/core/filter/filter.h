#pragma once

#include "zf_common_typedef.h"

/******************************************************************************
 * 一阶低通滤波器 (First-Order Low Pass Filter)
 ******************************************************************************/
typedef struct {
    float alpha;    // 滤波系数 (0~1)。越接近0越平滑但延迟越大，越接近1响应越快但噪声大。
                    // 计算公式参考: alpha = dt / (RC + dt)
    float last_out; // 上次输出值
} filter_lp1_t;

/**
 * @brief 初始化一阶低通滤波器
 */
void filter_lp1_init(volatile filter_lp1_t *filter, float alpha);

/**
 * @brief 一阶低通滤波计算
 * @param filter 滤波器对象
 * @param input  本次新采集的数据
 * @return 滤波后的数据
 */
float filter_lp1_calc(volatile filter_lp1_t *filter, float input);

/******************************************************************************
 * 巴特沃斯低通滤波器 (Butterworth Low Pass Filter - 2阶)
 * 具有最平坦的通带频率响应，相比一阶衰减更陡峭
 ******************************************************************************/
typedef struct {
    // 滤波器系数 (由采样频率和截止频率计算得出)
    float b0, b1, b2;
    float a1, a2;
    
    // 历史状态缓存
    float x1, x2; // 上一次、上上次输入
    float y1, y2; // 上一次、上上次输出
} filter_bw2_t;

/**
 * @brief 初始化二阶巴特沃斯低通滤波器
 * @param filter 滤波器对象
 * @param sample_freq_hz 系统的采样频率 (Hz)，例如 1000Hz (1ms周期)
 * @param cutoff_freq_hz 期望的截止频率 (Hz)，需小于采样率的一半(奈奎斯特准则)
 */
void filter_bw2_init(volatile filter_bw2_t *filter, float sample_freq_hz, float cutoff_freq_hz);

/**
 * @brief 二阶巴特沃斯滤波计算
 */
float filter_bw2_calc(volatile filter_bw2_t *filter, float input);

/******************************************************************************
 * 二阶贝塞尔低通滤波器 (Bessel Low Pass Filter - 2nd order)
 * 相比巴特沃斯：群延迟最平坦，阶跃响应无过冲，适合平滑位置输入
 ******************************************************************************/
typedef struct {
    float b0, b1, b2;
    float a1, a2;
    float x1, x2;
    float y1, y2;
} filter_be2_t;

void filter_be2_init(volatile filter_be2_t *filter, float sample_freq_hz, float cutoff_freq_hz);
float filter_be2_calc(volatile filter_be2_t *filter, float input);

/******************************************************************************
 * Alpha-Beta 滤波器 (Alpha-Beta Filter)
 * 用于同时估计系统的状态(位置)和状态变化率(速度)，具有预测和滞后补偿能力
 ******************************************************************************/
typedef struct {
    float alpha;    // 位置滤波系数 (0~1)
    float beta;     // 速度滤波系数 (0~1)
    float dt;       // 采样周期 (单位: s)
    
    float pos;      // 估计的位置状态 (Position)
    float vel;      // 估计的速度状态 (Velocity)
} filter_ab_t;

/**
 * @brief 初始化 Alpha-Beta 滤波器
 * @param filter 滤波器对象
 * @param alpha  位置增益 (通常取 0.5 左右，视噪声而定)
 * @param beta   速度增益 (通常取值较小，如 0.1)
 * @param dt     采样周期 (秒)
 */
void filter_ab_init(volatile filter_ab_t *filter, float alpha, float beta, float dt);

/**
 * @brief Alpha-Beta 滤波计算
 * @param filter 滤波器对象
 * @param input  本次新采集的测量值
 * @return 滤波后的位置数据
 */
float filter_ab_calc(volatile filter_ab_t *filter, float input);
float filter_ab_get_vel(volatile filter_ab_t *filter);

/******************************************************************************
 * 中值滤波器 (Median Filter)
 * 适用于去除偶发的尖峰噪声，非线性滤波器，不会引入相位延迟
 ******************************************************************************/
typedef struct {
    float buffer[8];    // 内置缓冲区，最大支持 8 个点（足够处理绝大多数跳动）
    uint8 size;         // 实际使用的窗口大小
    uint8 index;        // 当前写入位置
    uint8 count;        // 已写入样本数量（用于启动阶段）
} filter_median_t;

/**
 * @brief 初始化中值滤波器
 * @param size 实际窗口大小 (建议取 3, 5, 7)
 */
void filter_median_init(volatile filter_median_t *filter, uint8 size);

/**
 * @brief 中值滤波计算
 */
float filter_median_calc(volatile filter_median_t *filter, float input);


/******************************************************************************
 * 跟踪微分器 (Tracking Differentiator — Han Jingqing ADRC)
 * 从含噪位置信号中提取高质量速度, 非线性, 打破线性滤波器的噪声-滞后权衡
 *
 *   x1 = x1 + h * x2
 *   x2 = x2 + h * fhan(x1 - input, x2, r, h0)
 *
 * r:  快慢因子 (加速度上限), 物理意义 = 最大允许加速度 cm/s²
 * h0: 滤波因子, 通常取 3~10×h。越大越平滑但延迟越大
 ******************************************************************************/
typedef struct {
    float r;       /* 快慢因子 (加速度上限) */
    float h;       /* 采样周期 (s) */
    float h0;      /* 滤波因子 (s) */
    float x1;      /* 滤波后位置 */
    float x2;      /* 估计速度 */
} filter_td_t;

void  filter_td_init(filter_td_t *td, float r, float h, float h0);
float filter_td_calc(filter_td_t *td, float input);
float filter_td_get_vel(filter_td_t *td);

