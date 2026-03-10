#ifndef _DEVICE_DATA_LINK_H_
#define _DEVICE_DATA_LINK_H_

#include "zf_common_typedef.h"
#include "zf_driver_uart.h"

// 具体设备的操作接口 (VTable)
typedef struct {
    uint8  (*init)(void *obj_data, const void *cfg);
    uint32 (*send)(void *obj_data, const uint8 *buff, uint32 len);
    uint32 (*read)(void *obj_data, uint8 *buff, uint32 len);
    void   (*rx_isr)(void *obj_data);
    int32  (*get_uart_index)(const void *obj_data);
} data_link_ops_t;

// 统一数据链路对象结构体 (仿 imu_obj_t)
typedef struct {
    uint8 status;
    uint64_t obj_data[256];     // 预留足够空间 (2048 Bytes) 用于存放具体通信对象的内容 (如 WIFI_SPI 庞大的 FIFO 缓冲池)
    const data_link_ops_t *ops; // 操作函数表
} data_link_t;


#ifdef __cplusplus
extern "C"
{
#endif

    // 统一工厂接口：通过 ops + 配置对象初始化 data_link
    // 例如：data_link_init(wifi_spi_get_ops(), &cfg);
    data_link_t data_link_init(const data_link_ops_t *ops, const void *cfg);

    // 发送数据块
    uint32 data_link_send(data_link_t *link, const uint8 *buff, uint32 len);

    // 轮询读取数据块
    uint32 data_link_read(data_link_t *link, uint8 *buff, uint32 len);

    // 在 data_link 对象放到最终存储位置后，注册其 ISR 路由信息
    void data_link_attach(data_link_t *link);

    // UART 接收中断统一入口：根据 UART 号分发到对应 data_link 实例
    void data_link_uart_isr(uart_index_enum uart_index);

#ifdef __cplusplus
}
#endif

#endif // _DEVICE_DATA_LINK_H_
