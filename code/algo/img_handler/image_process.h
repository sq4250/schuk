/*********************************************************************************************************************
* FileName:         image_process.h
* Description:      图像处理 - 二值化和连通域标识
********************************************************************************************************************/

#ifndef _IMAGE_PROCESS_H_
#define _IMAGE_PROCESS_H_

#include "shared_memory.h"
#include "zf_common_typedef.h"

// 二值化阈值
#define BINARY_THRESHOLD 230

// 标记颜色（红色的灰度值约为76）
#define MARK_COLOR 76

// 连通域信息结构体
typedef struct
{
    uint16 center_x;      // 绝对坐标
    uint16 center_y;
    int16 offset_x;       // 相对于图像中心的偏移
    int16 offset_y;
    uint32 area;
    uint8 found;
} RegionInfo;

SHARED_MEMORY_DECLARE(RegionInfo, image_region);

// 函数声明
void image_binary(uint8 *image, uint16 width, uint16 height, uint8 threshold);
void find_largest_region(uint8 *image, uint16 width, uint16 height, RegionInfo *info);
void mark_region(uint8 *image, uint16 width, uint16 height, RegionInfo *info);

#endif
