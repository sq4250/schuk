#ifndef _ALGO_TD_H_
#define _ALGO_TD_H_

#include "zf_common_typedef.h"

// 跟踪微分器结构体
typedef struct {
    float r;  // 速度因子，决定跟踪快慢（越大跟踪越快，但噪声越大）
    float h;  // 步长，一般系统对应的计算周期(或稍大于计算周期以滤波)
    
    float v1; // 跟踪信号产生的位置量 (滤波后的位置)
    float v2; // 跟踪信号产生的速度量 (位置的微分)
} filter_td_t;

// 初始化TD滤波器
// r: 速度因子，依据需求调整(如100~500)
// h: 采样周期或积分步长(如0.01对应10ms)
void filter_td_init(filter_td_t *td, float r, float h);

// 进行一次TD迭代，input为当前测量到的位置(例如out_x)
// 执行完毕后，td->v1 为滤波后的位置，td->v2 为微分速度
void filter_td_calc(filter_td_t *td, float input);

#endif
