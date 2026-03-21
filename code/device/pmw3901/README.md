# PMW3901 光流传感器驱动

PMW3901 是 PixArt 的光流传感器，用于测量表面相对运动。

## 接口函数

```c
pmw3901_obj_t pmw3901_init(spi_index_enum spi,
                           spi_sck_pin_enum sck,
                           spi_mosi_pin_enum mosi,
                           spi_miso_pin_enum miso,
                           gpio_pin_enum cs);

void pmw3901_update(device_handle_t *handle);
pmw3901_data_t pmw3901_read(device_handle_t *handle, uint8 *updated);
```

## 设备对象结构

```c
typedef struct
{
    spi_index_enum spi;
    spi_sck_pin_enum sck;
    spi_mosi_pin_enum mosi;
    spi_miso_pin_enum miso;
    gpio_pin_enum cs;

    volatile uint8 status;  // 0: 未初始化, 1: 已初始化, 2: 硬件错误
    volatile int16 delta_x; // X 方向位移缓存
    volatile int16 delta_y; // Y 方向位移缓存
    volatile uint8 squal;   // 信号质量缓存
    volatile uint8 updated; // 数据更新标志
} pmw3901_obj_t;
```

## 数据结构

```c
typedef struct
{
    int16 delta_x;  // X 方向位移
    int16 delta_y;  // Y 方向位移
    uint8 squal;    // 信号质量 (0-255)
} pmw3901_data_t;
```

## 使用示例

### 初始化

```c
// 在 device_manager 中初始化
g_cm7_0_manager.pmw3901 = pmw3901_init(SPI_2,
                                       SPI2_CLK_P13_0,
                                       SPI2_MOSI_P13_1,
                                       SPI2_MISO_P13_2,
                                       P13_3);

device_init(&g_cm7_0_manager);
```

### 读取数据

```c
// 更新传感器数据
pmw3901_update(device_get(DEVICE_PMW3901));

// 读取数据
uint8 updated = 0;
pmw3901_data_t flow_data = pmw3901_read(device_get(DEVICE_PMW3901), &updated);

if (updated)
{
    // 使用光流数据
    int16 dx = flow_data.delta_x;
    int16 dy = flow_data.delta_y;
    uint8 quality = flow_data.squal;
}
```

## 硬件连接

- SPI Mode: Mode 3 (CPOL=1, CPHA=1)
- SPI 速度: 2MHz
- CS: 片选信号，低电平有效

## 注意事项

1. 传感器需要在距离表面 8-30cm 的范围内工作
2. 表面需要有纹理特征，不能是纯色
3. 光照条件会影响测量质量，squal 值可以用来判断数据可靠性
4. delta_x 和 delta_y 是相对位移，单位取决于传感器高度和表面特征
