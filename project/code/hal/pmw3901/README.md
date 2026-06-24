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
void pmw3901_reset_total(device_handle_t *handle);
```

## 设备对象结构

当前 `pmw3901_obj_t` 只保存总线与引脚配置，不保存运行期测量结果：

```c
typedef struct
{
    spi_index_enum spi;
    spi_sck_pin_enum sck;
    spi_mosi_pin_enum mosi;
    spi_miso_pin_enum miso;
    gpio_pin_enum cs;
} pmw3901_obj_t;
```

## 运行期数据结构

当前驱动的运行期测量结果保存在 `pmw3901_data_t` 中：

```c
typedef struct
{
    uint8 status;
    int16 delta_x;
    int16 delta_y;
    int32 total_x;
    int32 total_y;
    uint8 squal;
    uint8 updated;
} pmw3901_data_t;
```

字段含义：

- `status`：驱动状态，当前实现里 `0` 表示未初始化，`1` 表示可用，`2` 表示硬件错误
- `delta_x` / `delta_y`：本次更新得到的位移增量
- `total_x` / `total_y`：累计位移
- `squal`：信号质量
- `updated`：是否有新的测量结果

## 当前接口语义

### 初始化

```c
pmw3901_obj_t sensor = pmw3901_init(SPI_2,
                                    SPI2_CLK_P13_0,
                                    SPI2_MOSI_P13_1,
                                    SPI2_MISO_P13_2,
                                    P13_3);
```

初始化时会：

- 配置 SPI Mode 3
- 以 2MHz 速率初始化总线
- 执行上电复位与自检
- 下发厂商初始化寄存器序列
- 将运行期测量状态清零

### 更新数据

```c
pmw3901_update(device_get(DEVICE_PMW3901));
```

`pmw3901_update()` 会真正访问传感器寄存器，并刷新内部缓存：

- `delta_x / delta_y`
- `total_x / total_y`
- `squal`
- `updated`

### 读取数据

```c
uint8 updated = 0;
pmw3901_data_t flow_data = pmw3901_read(device_get(DEVICE_PMW3901), &updated);
```

读取时：

- 返回一份当前 `pmw3901_data_t` 快照
- 如果传入 `updated` 指针，会返回当前是否有新数据
- 读取完成后，驱动内部的 `updated` 标志会被清零

### 清零累计位移

```c
pmw3901_reset_total(device_get(DEVICE_PMW3901));
```

这个接口只清零 `total_x / total_y`，不会影响当前 `delta_x / delta_y`、状态或总线配置。

## 使用示例

下面是推荐接入方式示例：

```c
// 初始化并挂入 device_manager
g_cm7_0_manager.pmw3901 = pmw3901_init(SPI_2,
                                       SPI2_CLK_P13_0,
                                       SPI2_MOSI_P13_1,
                                       SPI2_MISO_P13_2,
                                       P13_3);

device_init(&g_cm7_0_manager);
```

```c
pmw3901_update(device_get(DEVICE_PMW3901));

uint8 updated = 0;
pmw3901_data_t flow_data = pmw3901_read(device_get(DEVICE_PMW3901), &updated);

if (updated)
{
    int16 dx = flow_data.delta_x;
    int16 dy = flow_data.delta_y;
    int32 total_x = flow_data.total_x;
    int32 total_y = flow_data.total_y;
    uint8 quality = flow_data.squal;
}
```

## 当前项目中的接入状态

- `DEVICE_PMW3901` 已经在 `device_manager` 中定义
- `device_manager_t` 中也预留了 `pmw3901_obj_t` 槽位
- 但当前主线 `init_cm7_0.c` 中的 PMW3901 初始化代码是注释掉的

所以文档中的初始化与读取代码应理解为**接入示例**，而不是“当前主线已经启用”。

## 硬件连接

- SPI Mode: Mode 3 (CPOL=1, CPHA=1)
- SPI 速度: 2MHz
- CS: 片选信号，低电平有效

## 注意事项

1. 传感器需要在距离表面合适的范围内工作。
2. 表面需要有足够纹理，不能是纯色或极弱特征面。
3. 光照条件会影响测量质量，`squal` 可用于辅助判断数据可靠性。
4. `delta_x / delta_y` 是相对位移增量，`total_x / total_y` 是从上次清零开始的累计值。
5. 当前驱动把运行期状态保存在内部静态数据里，而不是挂在 `pmw3901_obj_t` 本体上。
