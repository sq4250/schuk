#pragma once

#include "zf_common_typedef.h"
#include <string.h>

typedef struct {
    uint16 address;
} VL53LMZ_Platform;

#define VL53LMZ_NB_TARGET_PER_ZONE        1U

/* 精简输出: 只保留 distance_mm + target_status */
#define VL53LMZ_DISABLE_AMBIENT_PER_SPAD
#define VL53LMZ_DISABLE_NB_SPADS_ENABLED
#define VL53LMZ_DISABLE_SIGNAL_PER_SPAD
#define VL53LMZ_DISABLE_RANGE_SIGMA_MM
#define VL53LMZ_DISABLE_REFLECTANCE_PERCENT
#define VL53LMZ_DISABLE_MOTION_INDICATOR

uint8 RdByte(VL53LMZ_Platform *p_platform, uint16 RegisterAdress, uint8 *p_value);
uint8 WrByte(VL53LMZ_Platform *p_platform, uint16 RegisterAdress, uint8 value);
uint8 WrMulti(VL53LMZ_Platform *p_platform, uint16 RegisterAdress, uint8 *p_values, uint32 size);
uint8 RdMulti(VL53LMZ_Platform *p_platform, uint16 RegisterAdress, uint8 *p_values, uint32 size);
void  SwapBuffer(uint8 *buffer, uint16 size);
uint8 WaitMs(VL53LMZ_Platform *p_platform, uint32 TimeMs);
