# SD 卡驱动 (SD Card Driver)

基于 SPI 的 SD 卡驱动，支持原始扇区读写，并封装了常用数据类型的便捷读写接口。  
每个扇区大小固定为 **512 字节**，`offset` 为扇区内字节偏移。

---

## 快速配置

在 `sd_card.h` 中可调整：

| 宏 | 默认值 | 说明 |
|---|---|---|
| `SD_SPI_BAUD_LOW` | `28000` | 初始化阶段低速（Hz） |
| `SD_SPI_BAUD_HIGH` | `36000000` | 正常工作高速（Hz） |
| `SD_SECTOR_SIZE` | `512` | 扇区大小（固定） |

---

## API 说明

### 初始化

```c
sd_obj_t sd_card_init(spi_index_enum spi,
                      spi_sck_pin_enum sck, spi_mosi_pin_enum mosi,
                      spi_miso_pin_enum miso, gpio_pin_enum cs);
```

### 基础读写（原始扇区）

```c
// 读取 count 个扇区到 buf（buf 大小 >= count * 512）
uint8 sd_card_read(sd_obj_t *sd, uint8 *buf, uint32 sector, uint8 count);

// 从 buf 写入 count 个扇区（返回 0 成功）
uint8 sd_card_write(sd_obj_t *sd, const uint8 *buf, uint32 sector, uint8 count);

// 获取总扇区数（换算容量：sector_count * 512 字节）
uint32 sd_card_get_sector_count(sd_obj_t *sd);
```

### 便捷写入（指定类型 → 指定扇区 + 偏移）

```c
uint8 sd_card_write_string(sd_obj_t *sd, const char *str, uint32 sector);
uint8 sd_card_write_uint8 (sd_obj_t *sd, uint8  data, uint32 sector, uint16 offset);
uint8 sd_card_write_uint16(sd_obj_t *sd, uint16 data, uint32 sector, uint16 offset);
uint8 sd_card_write_uint32(sd_obj_t *sd, uint32 data, uint32 sector, uint16 offset);
uint8 sd_card_write_float (sd_obj_t *sd, float  data, uint32 sector, uint16 offset);
uint8 sd_card_write_struct(sd_obj_t *sd, const void *data, uint16 size, uint32 sector, uint16 offset);
uint8 sd_card_write_array2d(sd_obj_t *sd, const void *array,
                            uint16 rows, uint16 cols, uint16 element_size,
                            uint32 start_sector, uint16 offset);
// ... 以及 int8/int16/int32/buffer 版本，见头文件
```

### 便捷读取

```c
uint8 sd_card_read_string(sd_obj_t *sd, char *str, uint16 max_len, uint32 sector, uint16 offset);
uint8 sd_card_read_float (sd_obj_t *sd, float *data, uint32 sector, uint16 offset);
uint8 sd_card_read_struct(sd_obj_t *sd, void *data, uint16 size, uint32 sector, uint16 offset);
// ... 以及其他类型版本，见头文件
```

> 所有接口返回 `0` 表示成功，非 `0` 表示失败。

---

## 使用示例

```c
#include "sd_card.h"

// 初始化
sd_obj_t sd = sd_card_init(SPI_0,
                            SPI0_SCK_P15_3, SPI0_MOSI_P15_4,
                            SPI0_MISO_P15_5, P15_6);

// 写入一个浮点数到扇区 100，偏移 0
float speed = 3.14f;
sd_card_write_float(&sd, speed, 100, 0);

// 从同一位置读回
float readback;
sd_card_read_float(&sd, &readback, 100, 0);

// 写入结构体（例如记录一帧 IMU 数据）
typedef struct { float ax, ay, az, gx, gy, gz; } log_t;
log_t log_data = {1.0f, 0.0f, 9.8f, 0.1f, 0.0f, 0.0f};
sd_card_write_struct(&sd, &log_data, sizeof(log_t), 200, 0);
```

---

## 支持的 SD 卡类型

| 类型宏 | 说明 |
|---|---|
| `SD_TYPE_V1` | SD v1.x |
| `SD_TYPE_V2` | SD v2.0 (SDSC) |
| `SD_TYPE_V2HC` | SDHC/SDXC（大容量） |
| `SD_TYPE_MMC` | MMC 卡 |
