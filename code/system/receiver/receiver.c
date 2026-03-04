/*********************************************************************************************************************
 * 文件名称          receiver
 * 设计说明          采用回调函数机制实现解耦，不直接操作PID参数
 ********************************************************************************************************************/

#include "receiver.h"
#include "rte.h"

#if RECEIVER_COMM_MODE == RECEIVER_MODE_WIFI_SPI
    #include "device_manager.h"
#elif RECEIVER_COMM_MODE == RECEIVER_MODE_UART
    #include "zf_device_wireless_uart.h"
    #include "zf_driver_uart.h"
#endif

// 接收缓冲区
static vuint8 receiver_buffer[RECEIVER_PACKET_SIZE];
static vuint32 receiver_buffer_index = 0;
static receiver_state_enum receiver_state = RECEIVER_STATE_IDLE;

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     计算校验和
// 参数说明     *data           数据指针
// 参数说明     len             数据长度
// 返回参数     vuint8           校验和
//-------------------------------------------------------------------------------------------------------------------
static vuint8 receiver_calculate_checksum(const vuint8 *data, vuint32 len)
{
    vuint8 checksum = 0;
    for (vuint32 i = 0; i < len; i++)
    {
        checksum ^= data[i];
    }
    return checksum;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     发送应答信号
// 参数说明     pid_index       PID控制器索引
// 参数说明     status          应答状态 (RECEIVER_ACK_SUCCESS 或 RECEIVER_ACK_ERROR)
// 返回参数     void
//-------------------------------------------------------------------------------------------------------------------
static void receiver_send_ack(vuint8 pid_index, vuint8 status)
{
    vuint8 ack_packet[RECEIVER_ACK_PACKET_SIZE];

    // 构建应答数据包
    ack_packet[0] = RECEIVER_ACK_HEADER_0; // 帧头字节0
    ack_packet[1] = RECEIVER_ACK_HEADER_1; // 帧头字节1
    ack_packet[2] = pid_index;             // PID索引
    ack_packet[3] = status;                // 状态

    // 发送应答数据包
#if RECEIVER_COMM_MODE == RECEIVER_MODE_WIFI_SPI
    device_handle_t *wifi_handle = device_get(DEVICE_WIFI_SPI);
    if (wifi_handle && wifi_handle->device)
    {
        wifi_spi_obj_t *wifi_obj = (wifi_spi_obj_t *)wifi_handle->device;
        wifi_spi_send_buffer(wifi_obj, ack_packet, RECEIVER_ACK_PACKET_SIZE);
    }
#elif RECEIVER_COMM_MODE == RECEIVER_MODE_UART
    wireless_uart_send_buffer(ack_packet, RECEIVER_ACK_PACKET_SIZE);
#endif
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     解析数据包
// 参数说明     *packet         数据包指针
// 参数说明     len             数据包长度
// 返回参数     vuint8           0-解析成功 1-解析失败
//-------------------------------------------------------------------------------------------------------------------
static vuint8 receiver_parse_packet(const vuint8 *packet, vuint32 len)
{
    vuint8 pid_index = 0;

    // 检查数据包长度
    if (len != RECEIVER_PACKET_SIZE)
    {
        return 1;
    }

    // 检查帧头
    if (packet[0] != RECEIVER_PACKET_HEADER_0 || packet[1] != RECEIVER_PACKET_HEADER_1)
    {
        return 1;
    }

    // 检查PID索引
    pid_index = packet[2];
    if (pid_index >= RECEIVER_PID_COUNT)
    {
        // 发送失败应答
        receiver_send_ack(pid_index, RECEIVER_ACK_ERROR);
        return 1;
    }

    // 检查校验和
    vuint8 received_checksum = packet[RECEIVER_PACKET_SIZE - 1];
    vuint8 calculated_checksum = receiver_calculate_checksum(packet, RECEIVER_PACKET_SIZE - 1);
    if (received_checksum != calculated_checksum)
    {
        // 发送失败应答
        receiver_send_ack(pid_index, RECEIVER_ACK_ERROR);
        return 1;
    }

    // 提取PID参数（从字节数组转换为float数组）
    float params[RECEIVER_PARAMS_PER_PID];
    const vuint8 *param_bytes = &packet[3];
    for (vuint32 i = 0; i < RECEIVER_PARAMS_PER_PID; i++)
    {
        // 将4个字节转换为float（小端序）
        union
        {
            float f;
            vuint8 b[4];
        } converter;

        converter.b[0] = param_bytes[i * 4 + 0];
        converter.b[1] = param_bytes[i * 4 + 1];
        converter.b[2] = param_bytes[i * 4 + 2];
        converter.b[3] = param_bytes[i * 4 + 3];

        params[i] = converter.f;
    }

    // 测试输出：打印接收到的PID参数
    printf("\r\n[Receiver] 收到PID参数更新\r\n");
    printf("PID索引: %d\r\n", pid_index);
    printf("参数列表: kp=%.3f, ki=%.3f, kd=%.3f, kp2=%.3f\r\n",
           params[0], params[1], params[2], params[3]);
    printf("其他参数: dt=%.1f, run_flag=%.0f, err_limit_flag=%.0f, err_max=%.3f\r\n",
           params[4], params[5], params[6], params[7]);
    printf("          integrate_limit_flag=%.0f, integrate_max=%.3f\r\n",
           params[8], params[9]);
    printf("          integrate_separation_flag=%.0f, integrate_separation_err=%.3f\r\n",
           params[10], params[11]);
    printf("          control_output_limit_flag=%.0f, control_output_max=%.3f, polarity=%.0f\r\n",
           params[12], params[13], params[14]);
    printf("[Receiver] 参数更新完成，已发送应答\r\n\r\n");

    // 将收到的PID参数写入RTE系统
    rte_pid_tune_t tune_data;
    tune_data.id = (pid_id_e)pid_index;
    tune_data.p = params[0];
    tune_data.i = params[1];
    tune_data.d = params[2];
    // 目前作为壳子接收，写入RTE即可，其余参数暂不处理
    rte_write_pid_tune(&tune_data);

    // 发送成功应答
    receiver_send_ack(pid_index, RECEIVER_ACK_SUCCESS);

    return 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     接收器初始化
//-------------------------------------------------------------------------------------------------------------------
vuint8 receiver_init(void)
{
    receiver_state = RECEIVER_STATE_IDLE;
    receiver_buffer_index = 0;
    return 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     接收器字节处理函数（可在中断中调用）
//-------------------------------------------------------------------------------------------------------------------
void receiver_byte_handler(vuint8 byte)
{
    switch (receiver_state)
    {
    case RECEIVER_STATE_IDLE:
        // 等待帧头第一个字节
        if (byte == RECEIVER_PACKET_HEADER_0)
        {
            receiver_buffer[0] = byte;
            receiver_buffer_index = 1;
            receiver_state = RECEIVER_STATE_RECEIVING;
        }
        break;

    case RECEIVER_STATE_RECEIVING:
        // 接收数据包
        receiver_buffer[receiver_buffer_index] = byte;
        receiver_buffer_index++;

        // 检查是否接收完整数据包
        if (receiver_buffer_index >= RECEIVER_PACKET_SIZE)
        {
            // 解析数据包（内部会发送应答信号）
            if (receiver_parse_packet(receiver_buffer, RECEIVER_PACKET_SIZE) == 0)
            {
                receiver_state = RECEIVER_STATE_COMPLETE;
            }
            else
            {
                receiver_state = RECEIVER_STATE_ERROR;
            }

            // 重置接收状态
            receiver_buffer_index = 0;
            receiver_state = RECEIVER_STATE_IDLE;
        }
        // 检查帧头第二个字节是否正确
        else if (receiver_buffer_index == 1 && byte != RECEIVER_PACKET_HEADER_1)
        {
            // 帧头第二个字节不匹配，重置状态
            receiver_buffer_index = 0;
            receiver_state = RECEIVER_STATE_IDLE;
        }
        break;

    case RECEIVER_STATE_COMPLETE:
    case RECEIVER_STATE_ERROR:
        // 自动重置到空闲状态
        receiver_state = RECEIVER_STATE_IDLE;
        receiver_buffer_index = 0;
        break;

    default:
        receiver_state = RECEIVER_STATE_IDLE;
        receiver_buffer_index = 0;
        break;
    }
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     获取接收器状态
//-------------------------------------------------------------------------------------------------------------------
receiver_state_enum receiver_get_state(void)
{
    return receiver_state;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     重置接收器状态
//-------------------------------------------------------------------------------------------------------------------
void receiver_reset(void)
{
    receiver_state = RECEIVER_STATE_IDLE;
    receiver_buffer_index = 0;
}

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     接收器任务函数（在主循环中周期调用）
// 本函数仅在 WIFI_SPI 模式下编译
//-------------------------------------------------------------------------------------------------------------------
#if RECEIVER_COMM_MODE == RECEIVER_MODE_WIFI_SPI
void receiver_task(void)
{
    device_handle_t *wifi_handle = device_get(DEVICE_WIFI_SPI);
    if (wifi_handle && wifi_handle->device)
    {
        wifi_spi_obj_t *wifi_obj = (wifi_spi_obj_t *)wifi_handle->device;
        vuint8 buffer[32]; // 每次读取最多32字节
        uint32 read_len = wifi_spi_read_buffer(wifi_obj, buffer, sizeof(buffer));
        for (uint32 i = 0; i < read_len; i++)
        {
            receiver_byte_handler(buffer[i]);
        }
    }
}
#endif

//-------------------------------------------------------------------------------------------------------------------
// 函数简介     接收器中断回调函数（在串口中断中调用）
// 本函数仅在 UART 模式下编译
//-------------------------------------------------------------------------------------------------------------------
#if RECEIVER_COMM_MODE == RECEIVER_MODE_UART
void receiver_uart_callback(void)
{
    vuint8 byte;
    // 从无线串口读取一个字节并处理
    if (uart_query_byte(WIRELESS_UART_INDEX, &byte))
    {
        receiver_byte_handler(byte);
    }
}
#endif
