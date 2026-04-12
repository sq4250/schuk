# SPL06 Driver

基于 `C2684428_压力传感器_SPL06-001_规格书_WJ83860.PDF` 实现的 SPL06-001 I2C 驱动。

## 默认配置

- 压力: `4Hz + 64x oversampling`
- 温度: `4Hz + single oversampling`
- 温度源: 外部温度传感器
- 连续压温后台测量

默认配置对应 `spl06_get_default_config()`，也可以在 `spl06_init(..., &config)` 里自定义。

## 最小用法

```c
#include "spl06.h"
#include "device_types.h"

static spl06_obj_t baro;
static device_handle_t baro_handle;

void app_init(void)
{
    baro = spl06_init(P19_2, P19_1, SPL06_I2C_ADDR_DEFAULT, NULL);
    baro_handle.device = &baro;
    baro_handle.type = DEVICE_SPL06;
}

void app_loop(void)
{
    spl06_data_t data;

    if (SPL06_STATUS_VALID == spl06_update(&baro_handle))
    {
        data = spl06_read(&baro_handle, NULL);
        // data.pressure_pa
        // data.pressure_hpa
        // data.temperature_c
    }
}
```
