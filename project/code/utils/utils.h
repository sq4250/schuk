#pragma once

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
        uint32 u32;
        float   f32;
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

    total = (*value1 >= 0.f ? *value1 : -*value1) + (*value2 >= 0.f ? *value2 : -*value2);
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

    total = (*value1 >= 0.f ? *value1 : -*value1)
          + (*value2 >= 0.f ? *value2 : -*value2)
          + (*value3 >= 0.f ? *value3 : -*value3);
    if (total <= limit)
    {
        return;
    }

    scale = limit / total;
    *value1 *= scale;
    *value2 *= scale;
    *value3 *= scale;
}
