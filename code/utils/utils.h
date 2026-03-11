#ifndef _UTILS_H_
#define _UTILS_H_

#include "zf_common_typedef.h"

// ============================================================================
// Compiler Compatibility
// ============================================================================
#ifndef typeof
#if defined(__GNUC__) || defined(__clang__)
#define typeof __typeof__
#elif defined(__TASKING__)
#define typeof __typeof__
#else
#define typeof __typeof__
#endif
#endif

// ============================================================================
// Generic Macros
// ============================================================================
#define ABS(x)                     \
    ({                             \
        typeof(x) _tmp = (x);      \
        (_tmp >= 0) ? _tmp : -_tmp; \
    })

#define CLAMP(x, low, high)                                                   \
    do                                                                        \
    {                                                                         \
        typeof(x) _tmp = (x);                                                 \
        (x) = ((_tmp) < (low)) ? (low) : ((_tmp) > (high) ? (high) : (_tmp)); \
    } while (0)

#define CLAMP_LOW(x, low)                    \
    do                                       \
    {                                        \
        typeof(x) _tmp = (x);                \
        (x) = (_tmp < (low)) ? (low) : _tmp; \
    } while (0)

#define CLAMP_HIGH(x, high)                    \
    do                                         \
    {                                          \
        typeof(x) _tmp = (x);                  \
        (x) = (_tmp > (high)) ? (high) : _tmp; \
    } while (0)

// ============================================================================
// Floating-Point Helpers
// ============================================================================
static inline float utils_fp16_to_float(uint16 half)
{
    uint32 sign = (half >> 15) & 0x01;
    uint32 exponent = (half >> 10) & 0x1F;
    uint32 mantissa = half & 0x03FF;
    union
    {
        uint32 u32;
        float f32;
    } result;

    if (exponent == 0)
    {
        if (mantissa == 0)
        {
            result.u32 = sign << 31;
        }
        else
        {
            exponent = 1;
            while (!(mantissa & 0x0400))
            {
                mantissa <<= 1;
                exponent--;
            }
            mantissa &= 0x03FF;
            result.u32 = (sign << 31) | ((exponent + 127 - 15) << 23) | (mantissa << 13);
        }
    }
    else if (exponent == 31)
    {
        result.u32 = (sign << 31) | 0x7F800000 | (mantissa << 13);
    }
    else
    {
        result.u32 = (sign << 31) | ((exponent + 127 - 15) << 23) | (mantissa << 13);
    }

    return result.f32;
}

// ============================================================================
// Vector Helpers
// ============================================================================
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
