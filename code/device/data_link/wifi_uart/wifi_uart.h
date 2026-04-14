#ifndef _zf_device_wifi_uart_h_
#define _zf_device_wifi_uart_h_

#include "zf_common_typedef.h"
#include "zf_common_fifo.h"
#include "data_link.h"

//==============================================定义 WIFI_UART 基本参数===================================================
#define WIFI_UART_BUFFER_SIZE   (256)                                           // 定义接收缓存区大小
#define WIFI_UART_CONNECT_DELAY (200)                                           // 初始化完成后自动建立网络连接前的等待时间

//==============================================定义 WIFI_UART 参数结构体==================================================
typedef enum
{
    WIFI_UART_STATION,                                                          // 设备模式
    WIFI_UART_SOFTAP,                                                           // AP模式
}wifi_uart_mode_enum;

typedef enum
{
    WIFI_UART_COMMAND,                                                          // 使用命令的方式发送数据
    WIFI_UART_SERIANET,                                                         // 使用透传的方式发送数据
}wifi_uart_transfer_mode_enum;

typedef enum
{
    WIFI_UART_TCP_CLIENT,                                                       // 模块连接TCP服务器
    WIFI_UART_TCP_SERVER,                                                       // 模块作为TCP服务器
    WIFI_UART_UDP_CLIENT,                                                       // 模块启用UDP连接
}wifi_uart_connect_mode_enum;

typedef enum
{
    WIFI_UART_SERVER_OFF,                                                       // 模块未连接服务器
    WIFI_UART_SERVER_ON,                                                        // 模块已经连接服务器
}wifi_uart_connect_state_enum;

typedef enum
{
    WIFI_UART_LINK_0,                                                           // 模块当前链接 0
    WIFI_UART_LINK_1,                                                           // 模块当前链接 1
    WIFI_UART_LINK_2,                                                           // 模块当前链接 2
    WIFI_UART_LINK_3,                                                           // 模块当前链接 3
    WIFI_UART_LINK_4,                                                           // 模块当前链接 4
}wifi_uart_link_id_enum;

typedef struct
{
    uint8                           wifi_uart_version[12];                      // 固件版本         字符串形式
    uint8                           wifi_uart_mac[20];                          // 本机 MAC 地址    字符串形式
    uint8                           wifi_uart_local_ip[17];                     // 本机 IP 地址     字符串形式
    uint8                           wifi_uart_local_port[10];                   // 本机端口号       字符串形式
    uint8                           wifi_uart_remote_ip[5][17];                 // 远端 IP 地址     字符串形式
    wifi_uart_mode_enum             wifi_uart_mode;                             // WIFI 模式
    wifi_uart_transfer_mode_enum    wifi_uart_transfer_mode;                    // 当前传输模式
    wifi_uart_connect_mode_enum     wifi_uart_connect_mode;                     // 网络连接模式
    wifi_uart_connect_state_enum    wifi_uart_connect_state;                    // 服务器连接情况
}wifi_uart_information_struct;

typedef struct
{
    char *wifi_ssid;
    char *pass_word;

    uart_index_enum uart_index;
    uint32 uart_baud;
    uart_rx_pin_enum rx_pin;
    uart_tx_pin_enum tx_pin;
    gpio_pin_enum rts_pin;
    gpio_pin_enum rst_pin;
    uint8 use_hardware_rst;

    char* target_ip;
    char* target_port;
    char* local_port;
    wifi_uart_mode_enum wifi_mode;
    wifi_uart_transfer_mode_enum transfer_mode;
    wifi_uart_connect_mode_enum connect_mode;
} wifi_uart_config_t;

typedef struct
{
    wifi_uart_config_t           config;
    wifi_uart_information_struct information;
    fifo_struct                  rx_fifo;
    uint8                        rx_buffer[WIFI_UART_BUFFER_SIZE];
    uint8                        rx_data;
} wifi_uart_data_t;

//==============================================定义 WIFI_UART 参数结构体==================================================


//==============================================定义 WIFI_UART 基础函数===================================================
uint8   wifi_uart_disconnected_wifi         (void *obj_data);                                                               // 断开 WIFI 连接
uint8   wifi_uart_entry_serianet            (void *obj_data);                                                               // 打开透传模式
uint8   wifi_uart_exit_serianet             (void *obj_data);                                                               // 关闭透传模式

uint8   wifi_uart_connect_tcp_servers       (void *obj_data, char *ip, char *port, wifi_uart_transfer_mode_enum mode);     // 建立 TCP 连接
uint8   wifi_uart_connect_udp_client        (void *obj_data, char *ip, char *port, char *local_port, wifi_uart_transfer_mode_enum mode); // 建立 UDP 传输
uint8   wifi_uart_disconnect_link           (void *obj_data);                                                               // 断开连接 TCP Server 使用本接口将会断开所有连接
uint8   wifi_uart_disconnect_link_with_id   (void *obj_data, wifi_uart_link_id_enum link_id);                              // TCP Server 断开指定连接 TCP/UDP Client 将不会有反应

uint8   wifi_uart_entry_tcp_servers         (void *obj_data, char *port);                                                   // 建立 TCP 服务器
uint8   wifi_uart_exit_tcp_servers          (void *obj_data);                                                               // 关闭 TCP 服务器
uint8   wifi_uart_tcp_servers_check_link    (void *obj_data);                                                               // TCP Server 模式下检查当前链接数量 并获取 IP

uint32  wifi_uart_send_buffer               (void *obj_data, const uint8 *buff, uint32 len);                               // WIFI 模块数据发送函数
uint32  wifi_uart_tcp_servers_send_buffer   (void *obj_data, const uint8 *buff, uint32 len, wifi_uart_link_id_enum id);    // WIFI 模块作为 TCP Server 指定目标设备发送函数
uint32  wifi_uart_read_buffer               (void *obj_data, uint8 *buff, uint32 len);                                     // WIFI 模块数据接收函数

void    wifi_uart_callback                  (void *obj_data);                                                               // WIFI 模块串口回调函数
uint8   wifi_uart_init                      (void *obj_data, const void *cfg);                                              // WIFI 模块初始化函数
const data_link_ops_t *wifi_uart_get_ops    (void);
//==============================================定义 WIFI_UART 基础函数===================================================

#endif
