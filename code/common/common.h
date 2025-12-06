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

#endif