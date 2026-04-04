#include "td.h"
#include <math.h>

// 符号函数
static inline float td_sign(float x) {
    if (x > 0) return 1.0f;
    if (x < 0) return -1.0f;
    return 0.0f;
}

// 快速TD(最速控制函数) fhan() 算法
static float td_fhan(float v1, float v2, float r, float h) {
    float d = r * h * h;
    float a0 = h * v2;
    float y = v1 + a0;
    float a1 = sqrtf(d * (d + 8.0f * fabsf(y)));
    float a2 = a0 + td_sign(y) * (a1 - d) / 2.0f;
    
    float a = 0.0f;
    if (fabsf(y) <= d) {
        a = v1 + h * v2;
    } else {
        a = a2;
    }

    float fst = 0.0f;
    if (fabsf(a) <= d) {
        fst = -r * (a / d);
    } else {
        fst = -r * td_sign(a);
    }
    return fst;
}

void filter_td_init(filter_td_t *td, float r, float h) {
    td->r = r;
    td->h = h;
    td->v1 = 0;
    td->v2 = 0;
}

void filter_td_calc(filter_td_t *td, float input) {
    float fh = td_fhan(td->v1 - input, td->v2, td->r, td->h);
    // 跟踪更新，v1为滤波后的位置，v2为提取出的速度
    td->v1 = td->v1 + td->h * td->v2;
    td->v2 = td->v2 + td->h * fh;
}