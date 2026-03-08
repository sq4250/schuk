#ifndef _tft180_h_
#define _tft180_h_

#include "zf_common_typedef.h"
#include "zf_driver_gpio.h"
#include "zf_driver_spi.h"

//=================================================定义 TFT180 基本配置================================================
// Define Screen Type
// 0: Original (Unknown customized panel)
// 1: ST7735S 1.8 inch (HS180S10B)
// 2: ST7735S 0.96 inch (N096)
#define TFT180_TYPE (1)

#if (TFT180_TYPE == 0)
#define TFT180_OFFSET_X_START (0) // Adjusted in C file logic with hardcoded offsets
#define TFT180_OFFSET_Y_START (0)
#elif (TFT180_TYPE == 1)           // ST7735S 1.8 inch
#define TFT180_OFFSET_X_START (0)  // 1.8寸 ST7735S X偏移 (Based on manual tuning if needed, usually 0 or 2)
#define TFT180_OFFSET_Y_START (0)  // 1.8寸 ST7735S Y偏移
#elif (TFT180_TYPE == 2)           // ST7735S 0.96 inch (80x160)
#define TFT180_OFFSET_X_START (26) // 0.96寸 IPS 偏移
#define TFT180_OFFSET_Y_START (1)
#endif

//=================================================硬件 SPI 配置====================================================
#define TFT180_SPI_SPEED (60 * 1000 * 1000) // 硬件 SPI 速率

#define TFT180_DEFAULT_DISPLAY_DIR (TFT180_PORTAIT)    // 默认的显示方向
#define TFT180_DEFAULT_PENCOLOR (RGB565_RED)           // 默认的画笔颜色
#define TFT180_DEFAULT_BGCOLOR (RGB565_WHITE)          // 默认的背景颜色
#define TFT180_DEFAULT_DISPLAY_FONT (TFT180_8X16_FONT) // 默认的字体模式

//=================================================定义 TFT180 基本配置================================================

//=================================================定义 TFT180 参数结构体===============================================
typedef enum
{
    TFT180_PORTAIT = 0,       // 竖屏模式
    TFT180_PORTAIT_180 = 1,   // 竖屏模式  旋转180
    TFT180_CROSSWISE = 2,     // 横屏模式
    TFT180_CROSSWISE_180 = 3, // 横屏模式  旋转180
} tft180_dir_enum;

typedef enum
{
    TFT180_6X8_FONT = 0,   // 6x8      字体
    TFT180_8X16_FONT = 1,  // 8x16     字体
    TFT180_16X16_FONT = 2, // 16x16    字体 目前不支持
} tft180_font_size_enum;

//=================================================定义 TFT180 对象结构体===============================================
typedef struct
{
    // SPI 配置
    spi_index_enum spi;         // SPI 号
    spi_sck_pin_enum sck_pin;   // SPI SCK 引脚
    spi_mosi_pin_enum mosi_pin; // SPI MOSI 引脚
    spi_miso_pin_enum miso_pin; // SPI MISO 引脚

    // GPIO 控制引脚
    gpio_pin_enum dc_pin;  // 命令/数据切换引脚
    gpio_pin_enum cs_pin;  // 片选引脚
    gpio_pin_enum rst_pin; // 复位引脚
    gpio_pin_enum bl_pin;  // 背光引脚

    // 运行时状态
    uint16 width_max;                   // 当前屏幕宽度
    uint16 height_max;                  // 当前屏幕高度
    uint16 pencolor;                    // 画笔颜色
    uint16 bgcolor;                     // 背景颜色
    tft180_dir_enum display_dir;        // 显示方向
    tft180_font_size_enum display_font; // 字体类型
    uint8 status;                       // 设备状态 0-未初始化 1-正常
} tft180_obj_t;

//=================================================定义 TFT180 对象结构体===============================================

//=================================================声明 TFT180 基础函数================================================
void tft180_clear(void);                                                                               // TFT180 清屏函数
void tft180_full(const uint16 color);                                                                  // TFT180 屏幕填充函数
void tft180_fill_rect(uint16 x, uint16 y, uint16 w, uint16 h, const uint16 color);                     // TFT180 区域填充函数
void tft180_set_dir(tft180_dir_enum dir);                                                              // TFT180 设置显示方向
void tft180_set_font(tft180_font_size_enum font);                                                      // TFT180 设置显示字体
void tft180_set_color(const uint16 pen, const uint16 bgcolor);                                         // TFT180 设置显示颜色
void tft180_draw_point(uint16 x, uint16 y, const uint16 color);                                        // TFT180 画点函数
void tft180_draw_line(uint16 x_start, uint16 y_start, uint16 x_end, uint16 y_end, const uint16 color); // TFT180 画线函数

void tft180_show_char(uint16 x, uint16 y, const char dat);              // TFT180 显示字符
void tft180_show_string(uint16 x, uint16 y, const char dat[]);          // TFT180 显示字符串
void tft180_show_int(uint16 x, uint16 y, const int32 dat, uint8 num);   // TFT180 显示32位有符号 (去除整数部分无效的0)
void tft180_show_uint(uint16 x, uint16 y, const uint32 dat, uint8 num); // TFT180 显示32位无符号 (去除整数部分无效的0)
void tft180_show_float(uint16 x, uint16 y, const double dat, uint8 num, uint8 pointnum);

void tft180_show_binary_image(uint16 x, uint16 y, const uint8 *image, uint16 width, uint16 height, uint16 dis_width, uint16 dis_height);                    // TFT180 显示二值图像 数据每八个点组成一个字节数据
void tft180_show_gray_image(uint16 x, uint16 y, const uint8 *image, uint16 width, uint16 height, uint16 dis_width, uint16 dis_height, uint8 threshold);     // TFT180 显示 8bit 灰度图像 带二值化阈值
void tft180_show_rgb565_image(uint16 x, uint16 y, const uint16 *image, uint16 width, uint16 height, uint16 dis_width, uint16 dis_height, uint8 color_mode); // TFT180 显示 RGB565 彩色图像

void tft180_show_wave(uint16 x, uint16 y, const uint16 *wave, uint16 width, uint16 value_max, uint16 dis_width, uint16 dis_value_max); // TFT180 显示波形
void tft180_show_chinese(uint16 x, uint16 y, uint8 size, const uint8 *chinese_buffer, uint8 number, const uint16 color);               // TFT180 汉字显示
                                                                                                                                       // 1.8寸TFT屏幕初始化
tft180_obj_t tft180_init(spi_index_enum spi, spi_sck_pin_enum sck, spi_mosi_pin_enum mosi, spi_miso_pin_enum miso,
                         gpio_pin_enum dc, gpio_pin_enum cs, gpio_pin_enum rst, gpio_pin_enum bl);
//=================================================声明 TFT180 基础函数================================================

//=================================================声明 TFT180 扩展函数================================================
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     TFT180 显示小钻风图像
// 参数说明     p               图像数组指针
// 参数说明     width           图像实际宽度
// 参数说明     height          图像实际高度
// 返回参数     void
// 使用示例     tft180_displayimage7725(ov7725_image_binary[0], OV7725_W, OV7725_H);
// 备注信息     拓展的一键显示函数，默认无缩放，从屏幕坐标起始点开始显示
//-------------------------------------------------------------------------------------------------------------------
#define tft180_displayimage7725(p, width, height) (tft180_show_binary_image(0, 0, (p), OV7725_W, OV7725_H, (width), (height)))
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     TFT180 显示总钻风图像
// 参数说明     p               图像数组指针
// 参数说明     width           图像实际宽度
// 参数说明     height          图像实际高度
// 返回参数     void
// 使用示例     tft180_displayimage03x(mt9v03x_image[0], MT9V03X_W, MT9V03X_H);
// 备注信息     拓展的一键显示函数，默认无缩放，从屏幕坐标起始点开始显示
//-------------------------------------------------------------------------------------------------------------------
#define tft180_displayimage03x(p, width, height) (tft180_show_gray_image(0, 0, (p), MT9V03X_W, MT9V03X_H, (width), (height), 0))
//-------------------------------------------------------------------------------------------------------------------
// 函数简介     TFT180 显示凌瞳图像
// 参数说明     p               图像数组指针
// 参数说明     width           图像实际宽度
// 参数说明     height          图像实际高度
// 返回参数     void
// 使用示例     tft180_displayimage8660(scc8660_image[0], SCC8660_W, SCC8660_H);
// 备注信息     拓展的一键显示函数，默认无缩放，从屏幕坐标起始点开始显示
//-------------------------------------------------------------------------------------------------------------------
#define tft180_displayimage8660(p, width, height) (tft180_show_rgb565_image(0, 0, (p), SCC8660_W, SCC8660_H, (width), (height), 1))
//=================================================声明 TFT180 扩展函数================================================

#endif
