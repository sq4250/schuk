# STP23L 激光雷达驱动

STP23L 是一款多点 TOF 激光雷达，通过 UART 通信。  
驱动内置帧解析状态机，支持中断回调接收，一帧包含 **12 个测距点**。

---

## 快速配置

在 `stp23l.h` 中修改默认引脚：

| 宏 | 默认值 | 说明 |
|---|---|---|
| `STP23L_UART` | `UART_1` | 使用的串口编号 |
| `STP23L_TX_PIN` | `UART1_TX_P02_2` | TX 引脚 |
| `STP23L_RX_PIN` | `UART1_RX_P02_3` | RX 引脚 |
| `STP23L_BAUDRATE` | `230400` | 波特率 |
| `LIDAR_POINT_NUM` | `12` | 每帧测距点数量 |

---

## 数据结构

```c
// 单个测距点
typedef struct {
    int16_t  distance;   // 距离 (mm)
    uint16_t noise;      // 环境噪声
    uint32_t peak;       // 光强度
    uint8_t  confidence; // 可信度 (0~100)
    uint32_t intg;       // 积分次数
    int16_t  reftof;     // 芯片内部温度
} stp23l_data_t;

// 一帧数据（12 个点 + 时间戳）
typedef struct {
    stp23l_data_t points[LIDAR_POINT_NUM];
    uint32_t      timestamp;
} stp23l_frame_t;
```

---

## API 说明

```c
// 初始化，返回设备对象
stp23l_obj_t stp23l_init(uart_index_enum uartn,
                          uart_rx_pin_enum rx_pin,
                          uart_tx_pin_enum tx_pin,
                          uint32 baud);

// 控制命令
int stp23l_get_start(stp23l_obj_t *dev);      // 开始测量
int stp23l_send_stop_cmd(stp23l_obj_t *dev);  // 停止测量
int stp23l_send_reset_cmd(stp23l_obj_t *dev); // 复位
int stp23l_get_version(stp23l_obj_t *dev);    // 查询固件版本

// 取出最新一帧（线程安全复制）
// 返回 1 表示有新帧，0 表示没有
int stp23l_pop_frame(stp23l_obj_t *dev, stp23l_frame_t *out);

// 取出 ACK 结果
int stp23l_pop_ack(stp23l_obj_t *dev, stp23l_ack_result_t *out);

// 串口中断回调（在 UART 中断服务中调用）
void stp23l_receiver_callback(stp23l_obj_t *dev);
```

---

## 使用示例

```c
#include "stp23l.h"

stp23l_obj_t lidar;

void app_init(void)
{
    lidar = stp23l_init(STP23L_UART, STP23L_RX_PIN, STP23L_TX_PIN, STP23L_BAUDRATE);
    stp23l_get_start(&lidar); // 开始连续测量
}

// 在 UART 中断中调用
void uart1_irq_handler(void)
{
    stp23l_receiver_callback(&lidar);
}

// 在主循环中取帧
void app_loop(void)
{
    stp23l_frame_t frame;
    if (stp23l_pop_frame(&lidar, &frame))
    {
        // 读取第一个点的距离（单位: mm）
        int16_t dist = frame.points[0].distance;
        // 可信度过低时忽略此点
        if (frame.points[0].confidence > 50)
        {
            // use dist ...
        }
    }
}
```

---

## 协议说明

帧头为 4 字节 `0xAA` 前导码，后跟地址、命令、偏移、数据长度与校验。  
驱动内部通过状态机自动解析，用户无需关心协议细节。
