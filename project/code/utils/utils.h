#ifndef _UTILS_H_
#define _UTILS_H_

#include "zf_common_typedef.h"

// ============================================================================
// Compiler Compatibility
// ============================================================================
// ============================================================================
// Generic Macros
// ============================================================================
#define ABS(x) (((x) >= 0) ? (x) : -(x))
#define MIN(a, b) (((a) < (b)) ? (a) : (b))
#define MAX(a, b) (((a) > (b)) ? (a) : (b))

#define CLAMP(x, low, high)       \
    do                            \
    {                             \
        if ((x) < (low))          \
        {                         \
            (x) = (low);          \
        }                         \
        else if ((x) > (high))    \
        {                         \
            (x) = (high);         \
        }                         \
    } while (0)

#define CLAMP_LOW(x, low)         \
    do                            \
    {                             \
        if ((x) < (low))          \
        {                         \
            (x) = (low);          \
        }                         \
    } while (0)

#define CLAMP_HIGH(x, high)       \
    do                            \
    {                             \
        if ((x) > (high))         \
        {                         \
            (x) = (high);         \
        }                         \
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
        uint32 uint32;
        float float;
    } result;

    if (exponent == 0)
    {
        if (mantissa == 0)
        {
            result.uint32 = sign << 31;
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
            result.uint32 = (sign << 31) | ((exponent + 127 - 15) << 23) | (mantissa << 13);
        }
    }
    else if (exponent == 31)
    {
        result.uint32 = (sign << 31) | 0x7F800000 | (mantissa << 13);
    }
    else
    {
        result.uint32 = (sign << 31) | ((exponent + 127 - 15) << 23) | (mantissa << 13);
    }

    return result.float;
}

// ============================================================================
// Vector Helpers
// ============================================================================
static inline void normalize_2f(float *value1, float *value2, float limit)
{
    float total;
    float scale;

    if (value1 == 0 || value2 == 0)
    {
        return;
    }

    if (limit <= 0.0f)
    {
        return;
    }

    total = ABS(*value1) + ABS(*value2);
    if (total <= limit)
    {
        return;
    }

    scale = limit / total;
    *value1 *= scale;
    *value2 *= scale;
}

static inline void normalize_3f(float *value1, float *value2, float *value3, float limit)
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
