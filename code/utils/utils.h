#ifndef _COMMON_H_
#define _COMMON_H_

#include "zf_common_typedef.h"

// 编译器兼容：typeof 宏定义
#ifndef typeof
#if defined(__GNUC__) || defined(__clang__)
#define typeof __typeof__
#elif defined(__TASKING__)
#define typeof __typeof__
#else
// 对于不支持 typeof 的编译器，使用 __typeof__ 或定义替代方案
#define typeof __typeof__
#endif
#endif

// 绝对值
#define ABS(x)                     \
    ({                             \
        typeof(x) _tmp = (x);      \
        (_tmp >= 0) ? _tmp : -_tmp; \
    })

// 双边限幅
#define CLAMP(x, low, high)                                                   \
    do                                                                        \
    {                                                                         \
        typeof(x) _tmp = (x);                                                 \
        (x) = ((_tmp) < (low)) ? (low) : ((_tmp) > (high) ? (high) : (_tmp)); \
    } while (0)

// 下限
#define CLAMP_LOW(x, low)                    \
    do                                       \
    {                                        \
        typeof(x) _tmp = (x);                \
        (x) = (_tmp < (low)) ? (low) : _tmp; \
    } while (0)

// 上限
#define CLAMP_HIGH(x, high)                    \
    do                                         \
    {                                          \
        typeof(x) _tmp = (x);                  \
        (x) = (_tmp > (high)) ? (high) : _tmp; \
    } while (0)

static inline void normalize_3f_by_sum_limit(float *value1,
                                              float *value2,
                                              float *value3,
                                              float limit)
{
    float total;
    float scale;

    if (value1 == 0 || value2 == 0 || value3 == 0)
    {
        return;
    }

    if (limit <= 0.0f)
    {
        return;
    }

    total = ABS(*value1) + ABS(*value2) + ABS(*value3);
    if (total <= limit)
    {
        return;
    }

    scale = limit / total;
    *value1 *= scale;
    *value2 *= scale;
    *value3 *= scale;
}

#endif
