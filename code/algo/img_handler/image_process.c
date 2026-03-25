/*********************************************************************************************************************
* FileName:         image_process.c
* Description:      图像处理 - 二值化和连通域标识
********************************************************************************************************************/

#include "image_process.h"

SHARED_MEMORY_DEFINE(RegionInfo, image_region)

/*********************************************************************************************************************
* 函数名称: image_binary
* 功能说明: 图像二值化
* 参    数: image      - 图像数据指针
*          width      - 图像宽度
*          height     - 图像高度
*          threshold  - 二值化阈值
* 返 回 值: 无
********************************************************************************************************************/
void image_binary(uint8 *image, uint16 width, uint16 height, uint8 threshold)
{
    uint32 i;
    uint32 total = width * height;

    for(i = 0; i < total; i++)
    {
        image[i] = (image[i] >= threshold) ? 255 : 0;
    }
}

/*********************************************************************************************************************
* 函数名称: flood_fill
* 功能说明: 洪水填充算法，标记一个连通域
* 参    数: image   - 图像数据指针
*          visited - 访问标记数组
*          width   - 图像宽度
*          height  - 图像高度
*          x, y    - 起始坐标
*          bounds  - 输出边界信息（最小/最大x,y）
* 返 回 值: 连通域面积
********************************************************************************************************************/
static uint32 flood_fill(uint8 *image, uint8 *visited, uint16 width, uint16 height,
                         uint16 start_x, uint16 start_y,
                         uint16 *min_x, uint16 *max_x, uint16 *min_y, uint16 *max_y)
{
    uint32 area = 0;
    uint16 stack_x[500];  // 简单栈实现
    uint16 stack_y[500];
    int16 stack_top = 0;

    // 初始化边界
    *min_x = start_x;
    *max_x = start_x;
    *min_y = start_y;
    *max_y = start_y;

    // 压入起始点
    stack_x[stack_top] = start_x;
    stack_y[stack_top] = start_y;
    stack_top++;
    visited[start_y * width + start_x] = 1;

    // 四邻域方向
    int16 dx[4] = {0, 0, -1, 1};
    int16 dy[4] = {-1, 1, 0, 0};

    while(stack_top > 0)
    {
        // 弹出栈顶
        stack_top--;
        uint16 x = stack_x[stack_top];
        uint16 y = stack_y[stack_top];
        area++;

        // 更新边界
        if(x < *min_x) *min_x = x;
        if(x > *max_x) *max_x = x;
        if(y < *min_y) *min_y = y;
        if(y > *max_y) *max_y = y;

        // 检查四邻域
        for(uint8 i = 0; i < 4; i++)
        {
            int16 nx = x + dx[i];
            int16 ny = y + dy[i];

            // 边界检查
            if(nx >= 0 && nx < width && ny >= 0 && ny < height)
            {
                uint32 idx = ny * width + nx;
                // 如果是白色且未访问，且栈未满
                if(image[idx] == 255 && visited[idx] == 0 && stack_top < 500)
                {
                    visited[idx] = 1;
                    stack_x[stack_top] = nx;
                    stack_y[stack_top] = ny;
                    stack_top++;
                }
            }
        }
    }

    return area;
}

/*********************************************************************************************************************
* 函数名称: find_largest_region
* 功能说明: 查找最大白色连通域
* 参    数: image   - 图像数据指针
*          width   - 图像宽度
*          height  - 图像高度
*          info    - 输出连通域信息（中心坐标、面积等）
* 返 回 值: 无
********************************************************************************************************************/
void find_largest_region(uint8 *image, uint16 width, uint16 height, RegionInfo *info)
{
    uint16 x, y;
    uint32 max_area = 0;
    uint16 best_min_x = 0, best_max_x = 0, best_min_y = 0, best_max_y = 0;

    // 初始化输出信息
    info->center_x = 0;
    info->center_y = 0;
    info->offset_x = 0;
    info->offset_y = 0;
    info->area = 0;
    info->found = 0;

    // 创建访问标记数组
    static uint8 visited[188 * 120];  // 使用静态数组避免栈溢出
    uint32 i;
    for(i = 0; i < width * height; i++)
    {
        visited[i] = 0;
    }

    // 扫描图像，找到所有连通域
    for(y = 0; y < height; y++)
    {
        for(x = 0; x < width; x++)
        {
            uint32 idx = y * width + x;
            // 找到未访问的白色像素
            if(image[idx] == 255 && visited[idx] == 0)
            {
                uint16 min_x, max_x, min_y, max_y;
                // 进行洪水填充，获取该连通域信息
                uint32 area = flood_fill(image, visited, width, height, x, y,
                                        &min_x, &max_x, &min_y, &max_y);

                // 更新最大连通域
                if(area > max_area)
                {
                    max_area = area;
                    best_min_x = min_x;
                    best_max_x = max_x;
                    best_min_y = min_y;
                    best_max_y = max_y;
                }
            }
        }
    }

    // 如果找到了连通域，计算中心和偏移
    if(max_area > 0)
    {
        // 计算中心坐标
        uint16 center_x = (best_min_x + best_max_x) / 2;
        uint16 center_y = (best_min_y + best_max_y) / 2;

        // 计算相对于图像中心的偏移
        int16 image_center_x = width / 2;
        int16 image_center_y = height / 2;
        int16 offset_x = center_x - image_center_x;
        int16 offset_y = center_y - image_center_y;

        // 保存信息
        info->center_x = center_x;
        info->center_y = center_y;
        info->offset_x = offset_x;
        info->offset_y = offset_y;
        info->area = max_area;
        info->found = 1;
    }
}

/*********************************************************************************************************************
* 函数名称: mark_region
* 功能说明: 在图像上标记连通域（边界框和中心十字）
* 参    数: image   - 图像数据指针
*          width   - 图像宽度
*          height  - 图像高度
*          info    - 连通域信息
* 返 回 值: 无
********************************************************************************************************************/
void mark_region(uint8 *image, uint16 width, uint16 height, RegionInfo *info)
{
    if(!info->found) return;

    uint16 x, y;
    uint32 i;

    // 计算边界
    uint16 min_x = (info->center_x > info->offset_x) ? (info->center_x - info->offset_x) : 0;
    uint16 max_x = info->center_x + info->offset_x;
    uint16 min_y = (info->center_y > info->offset_y) ? (info->center_y - info->offset_y) : 0;
    uint16 max_y = info->center_y + info->offset_y;

    // 重新扫描找边界（因为info里没存边界）
    min_x = width;
    max_x = 0;
    min_y = height;
    max_y = 0;

    for(y = 0; y < height; y++)
    {
        for(x = 0; x < width; x++)
        {
            if(image[y * width + x] == 255)
            {
                if(x < min_x) min_x = x;
                if(x > max_x) max_x = x;
                if(y < min_y) min_y = y;
                if(y > max_y) max_y = y;
            }
        }
    }

    // 绘制上下边界
    for(x = min_x; x <= max_x && x < width; x++)
    {
        if(min_y < height) image[min_y * width + x] = MARK_COLOR;
        if(max_y < height) image[max_y * width + x] = MARK_COLOR;
    }

    // 绘制左右边界
    for(y = min_y; y <= max_y && y < height; y++)
    {
        if(min_x < width) image[y * width + min_x] = MARK_COLOR;
        if(max_x < width) image[y * width + max_x] = MARK_COLOR;
    }

    // 在中心画十字标记（长度为5像素）
    for(i = 0; i < 5; i++)
    {
        // 横线
        if(info->center_x + i - 2 < width && info->center_y < height)
            image[info->center_y * width + (info->center_x + i - 2)] = MARK_COLOR;
        // 竖线
        if(info->center_x < width && info->center_y + i - 2 < height)
            image[(info->center_y + i - 2) * width + info->center_x] = MARK_COLOR;
    }
}
