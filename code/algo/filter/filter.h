#ifndef _ALGO_FILTER_H_
#define _ALGO_FILTER_H_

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

typedef struct {
    float alpha;
    float last_out;
} filter_cf1_t;

/******************************************************************************
 * 一阶互补滤波器 (First-Order Complementary Filter)
 * 用于融合“预测值”和“测量值”，常见于 IMU 积分量与外部传感器校正量的融合
 ******************************************************************************/
/**
 * @brief 初始化一阶互补滤波器
 * @param filter 滤波器对象
 * @param alpha  预测分支权重 (0~1)，越接近1越信任预测值
 */
void filter_cf1_init(volatile filter_cf1_t *filter, float alpha);

/**
 * @brief 一阶互补滤波计算
 * @param filter        滤波器对象
 * @param predict_input 预测值，通常来自积分或模型
 * @param measure_input 测量值，通常来自低频但稳定的传感器
 * @return 融合后的输出值
 */
float filter_cf1_calc(volatile filter_cf1_t *filter, float predict_input, float measure_input);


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


#endif
