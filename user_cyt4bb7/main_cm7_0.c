/*********************************************************************************************************************
 * CYT4BB Opensourec Library 即（ CYT4BB 开源库）是一个基于官方 SDK 接口的第三方开源库
 * Copyright (c) 2022 SEEKFREE 逐飞科技
 *
 * 本文件是 CYT4BB 开源库的一部分
 *
 * CYT4BB 开源库 是免费软件
 * 您可以根据自由软件基金会发布的 GPL（GNU General Public License，即 GNU通用公共许可证）的条款
 * 即 GPL 的第3版（即 GPL3.0）或（您选择的）任何后来的版本，重新发布和/或修改它
 *
 * 本开源库的发布是希望它能发挥作用，但并未对其作任何的保证
 * 甚至没有隐含的适销性或适合特定用途的保证
 * 更多细节请参见 GPL
 *
 * 您应该在收到本开源库的同时收到一份 GPL 的副本
 * 如果没有，请参阅<https://www.gnu.org/licenses/>
 *
 * 额外注明：
 * 本开源库使用 GPL3.0 开源许可证协议 以上许可申明为译文版本
 * 许可申明英文版在 libraries/doc 文件夹下的 GPL3_permission_statement.txt 文件中
 * 许可证副本在 libraries 文件夹下 即该文件夹下的 LICENSE 文件
 * 欢迎各位使用并传播本程序 但修改内容时必须保留逐飞科技的版权声明（即本声明）
 *
 * 文件名称          main_cm7_0
 * 公司名称          成都逐飞科技有限公司
 * 版本信息          查看 libraries/doc 文件夹内 version 文件 版本说明
 * 开发环境          IAR 9.40.1
 * 适用平台          CYT4BB
 * 店铺链接          https://seekfree.taobao.com/
 *
 * 修改记录
 * 日期              作者                备注
 * 2024-1-4       pudding            first version
 ********************************************************************************************************************/

#include "../code/system/platform.h"

#if defined(ZF_PLATFORM_CYT4BB7) && defined(CY_CORE_CM7_0)

#include "zf_common_headfile.h"
#include "upper_comm.h"
#include "car_comm.h"
#include "init.h"
#include "device_manager.h"
#include "pmw3901.h"
#include "marker_detection.h"
#include "rotate_comp.h"
#include "zvel_esti.h"
#include "wifi_uart.h"

#define WIFI_SSID_TEST          "aaaa"
#define WIFI_PASSWORD_TEST      "12345678"

uint8 wifi_uart_test_buffer[] = "this is wifi uart test buffer";
uint8 wifi_uart_get_data_buffer[256];
uint16 data_length;

int main(void)
{
    clock_init(SYSTEM_CLOCK_250M);
    system_log_init();

    system_init_cm7_0();

    SYS_LOGI("CM7_0", "init done");

    target_point_t target_point = {0};

    while(wifi_uart_init(WIFI_SSID_TEST, WIFI_PASSWORD_TEST, WIFI_UART_STATION))
    {
        system_delay_ms(500);                                                   // 初始化失败 等待 500ms
    }

    if(1 != WIFI_UART_AUTO_CONNECT)                                             // 如果没有开启自动连接 就需要手动连接目标 IP
    {
        while(wifi_uart_connect_tcp_servers(                                    // 向指定目标 IP 的 TCP Server 端口建立 TCP 连接
            WIFI_UART_TARGET_IP,                                                // 这里使用与自动连接时一样的目标 IP 实际使用时也可以直接填写目标 IP 字符串
            WIFI_UART_TARGET_PORT,                                              // 这里使用与自动连接时一样的目标端口 实际使用时也可以直接填写目标端口字符串
            WIFI_UART_COMMAND))                                                 // 采用命令传输模式 当然你可以改成透传模式 实际上差别并不是很大
        {
            // 如果一直建立失败 考虑一下是不是没有接硬件复位
            printf("\r\n Connect TCP Servers error, try again.");
            system_delay_ms(500);                                               // 建立连接失败 等待 500ms
        }
    }

    printf("\r\nmodule version:%s", wifi_uart_information.wifi_uart_version);   // 模块固件版本
    printf("\r\nmodule mac    :%s", wifi_uart_information.wifi_uart_mac);       // 模块 MAC 信息
    printf("\r\nmodule ip     :%s", wifi_uart_information.wifi_uart_local_ip);  // 模块 IP 地址
    printf("\r\nmodule port   :%s", wifi_uart_information.wifi_uart_local_port);// 模块 PORT 信息

    // 发送测试数据至服务器
    data_length = (uint16)wifi_uart_send_buffer(wifi_uart_test_buffer, sizeof(wifi_uart_test_buffer));
    if(!data_length)
    {
        printf("\r\n send success.");
    }
    else
    {
        printf("\r\n %d bytes data send failed.", data_length);
    }

    while (true)
    {
        upper_comm_service_all();
        // car_comm_service_all();

        // if (shared_target_point_read(&target_point))
        // {
        //     uint32 now_tick = timer_get(TC_TIME2_CH0);
        //     uint32 frame_dt_tick = now_tick - last_frame_tick;
        //     float frame_dt_ms = (last_frame_tick == 0) ? 0.0f : (float)frame_dt_tick;
        //     last_frame_tick = now_tick;

        //     target_point_update();

                // printf("%.2f,%.2f,%.2f,%.2f\n",
                //        rotate_comp_get_x(),
                //        rotate_comp_get_y(),
                //        rotate_comp_get_vx(),
                //        rotate_comp_get_vy());
        // }
        // printf("%f,%f\n", zvel_esti_read(), zvel_esti_read_position());
        // 修改调用频率为20ms
        data_length = (uint16)wifi_uart_read_buffer(wifi_uart_get_data_buffer, sizeof(wifi_uart_get_data_buffer));

        if(data_length)                                                         // 如果接收到数据 则进行数据类型判断
        {
            if(strstr((char *)wifi_uart_get_data_buffer, "+IPD"))               // 判断数据格式是否是通过网络发送过来的数据
            {
                printf("\r\n Get data: <%s>.", wifi_uart_get_data_buffer);
                if(!wifi_uart_send_buffer(wifi_uart_get_data_buffer, data_length))
                {
                    printf("\r\n send success.");
                    memset(wifi_uart_get_data_buffer, 0, data_length);          // 数据发送完成 清空数据
                }
                else
                {
                    printf("\r\n %d bytes data send failed.", data_length);
                }
            }
        }
        system_delay_ms(100);
    }
}

#endif
