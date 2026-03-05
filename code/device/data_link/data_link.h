#ifndef _DEVICE_DATA_LINK_H_
#define _DEVICE_DATA_LINK_H_

#include "zf_common_typedef.h"

// 接收回调函数指针原型，用于接收单字节
typedef void (*link_rx_callback_t)(uint8_t byte);

// 具体设备的操作接口 (VTable)
typedef struct {
    uint8_t  (*init)(void *obj_data);
    uint32_t (*send)(void *obj_data, const uint8_t *buff, uint32_t len);
    uint32_t (*read)(void *obj_data, uint8_t *buff, uint32_t len);
    void     (*set_rx_cb)(void *obj_data, link_rx_callback_t cb);
} data_link_ops_t;

// 统一数据链路对象结构体 (仿 imu_obj_t)
typedef struct {
    uint8_t status;
    uint64_t obj_data[256];     // 预留足够空间 (2048 Bytes) 用于存放具体通信对象的内容 (如 WIFI_SPI 庞大的 FIFO 缓冲池)
    const data_link_ops_t *ops; // 操作函数表
    link_rx_callback_t rx_cb;   // 上层绑定的解包回调
} data_link_t;


#ifdef __cplusplus
extern "C"
{
#endif

    // 公共接口：初始化链路对象，通过外部传入具体的驱动 ops 进行多态绑定
    // 例如：data_link_init(&my_link, &bluetooth_ch9141_ops);
    uint8_t data_link_init(data_link_t *link, const data_link_ops_t *ops);

    // 发送数据块
    uint32_t data_link_send(data_link_t *link, const uint8_t *buff, uint32_t len);

    // 轮询读取数据块
    uint32_t data_link_read(data_link_t *link, uint8_t *buff, uint32_t len);

    // 挂载异步中断回传钩子
    void data_link_set_rx_callback(data_link_t *link, link_rx_callback_t cb);

#ifdef __cplusplus
}
#endif

#endif // _DEVICE_DATA_LINK_H_
