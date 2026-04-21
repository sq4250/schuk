#include "init.h"
#include "attitude.h"
#include "device_manager.h"
#include "motor.h"
#include "imu660ra.h"
#include "tfmini.h"
#include "pmw3901.h"
#include "zf_driver_pit.h"
#include "printf_redirect.h"
#include "uart_link.h"
#include "upper_comm.h"
#include "car_comm.h"
#include "pilot.h"
#include "test.h"
#include "algo/zvel_esti/zvel_esti.h"
#include "height.h"
#include "zf_device_tft180.h"
#include "wifi_uart.h"
#include "rotate_comp.h"


static device_manager_t g_cm7_0_manager;
static upper_comm_t s_console_upper_comm;
static car_comm_t s_car_comm;

static uart_link_config_t s_log_link_cfg = {
    .uart_index = UART_0,
    .baud_rate = 115200,
    .tx_pin = UART0_TX_P00_1,
    .rx_pin = UART0_RX_P00_0,
};

// static uart_link_config_t s_comm_link_cfg = {
//     .uart_index = UART_4,
//     .baud_rate = 115200,
//     .tx_pin = UART4_TX_P14_1,
//     .rx_pin = UART4_RX_P14_0,
// };
// static wifi_uart_config_t s_wifi_comm_link_cfg = {
//     .uart_index = UART_1,
//     .baud_rate = 115200,
//     .tx_pin = UART1_TX_P04_1,
//     .rx_pin = UART1_RX_P04_0,
//     .rts_pin = P22_6,
//     .hardware_rst = 1,
//     .rst_pin = P22_5,
//     .wifi_ssid = "SEEKFREE_2.4G",
//     .pass_word = "SEEKFREEV2",
//     .wifi_mode = WIFI_UART_STATION,
// };

static void system_msg_init_cm7_0(void);
static void system_device_init_cm7_0(void);
static void system_algo_init_cm7_0(void);
static void system_pit_init_cm7_0(void);

void system_init_cm7_0(void)
{
    system_log_init();
    system_msg_init_cm7_0();
    system_device_init_cm7_0();
    system_algo_init_cm7_0();
    system_pit_init_cm7_0();
}

static void system_msg_init_cm7_0(void)
{
    upper_comm_manager_clear();

    g_cm7_0_manager.log_link = data_link_init(uart_link_get_ops(), &s_log_link_cfg);
    // g_cm7_0_manager.comm = data_link_init(uart_link_get_ops(), &s_comm_link_cfg);
    printf_redirect_bind(&g_cm7_0_manager.log_link, s_log_link_cfg.uart_index);
    upper_comm_init(&s_console_upper_comm, &g_cm7_0_manager.log_link);
    upper_comm_manager_register(&s_console_upper_comm);

    // car_comm_init(&s_car_comm, &g_cm7_0_manager.comm);
    car_comm_init(&s_car_comm);
    wifi_uart_init("B207_SUPERCAR","88888888", WIFI_UART_STATION);

    while(wifi_uart_connect_udp_client(                                    // 向指定目标 IP 的 UDP Client 端口建立 UDP 连接
        WIFI_UART_TARGET_IP,                                                // 这里使用与自动连接时一样的目标 IP 实际使用时也可以直接填写目标 IP 字符串
        WIFI_UART_TARGET_PORT,                                              // 这里使用与自动连接时一样的目标端口 实际使用时也可以直接填写目标端口字符串
        WIFI_UART_LOCAL_PORT,
        WIFI_UART_SERIANET))                                                 // 采用命令传输模式 当然你可以改成透传模式 实际上差别并不是很大
    {
        // 如果一直建立失败 考虑一下是不是没有接硬件复位
        printf("\r\n Connect UDP Client error, try again.");
        system_delay_ms(500);                                               // 建立连接失败 等待 500ms
    }

    printf("\r\nmodule version:%s", wifi_uart_information.wifi_uart_version);   // 模块固件版本
    printf("\r\nmodule mac    :%s", wifi_uart_information.wifi_uart_mac);       // 模块 MAC 信息
    printf("\r\nmodule ip     :%s", wifi_uart_information.wifi_uart_local_ip);  // 模块 IP 地址
    printf("\r\nmodule port   :%s", wifi_uart_information.wifi_uart_local_port);// 模块 PORT 信息


}

static void system_device_init_cm7_0(void)
{
    g_cm7_0_manager.imu = imu_init(imu660ra_get_ops(), SPI_1,
                                   SPI1_CLK_P12_2, SPI1_MOSI_P12_1,
                                   SPI1_MISO_P12_0, P12_3);
    imu_set_orientation(&g_cm7_0_manager.imu, IMU_AXIS_Y_POS, IMU_AXIS_Z_POS);

    g_cm7_0_manager.tfmini = tfmini_init(P19_2, P19_1, TFMINI_DEFAULT_IIC_DELAY);

    // g_cm7_0_manager.pmw3901 = pmw3901_init(SPI_2,
    //                                        SPI2_CLK_P15_2,
    //                                        SPI2_MOSI_P15_1,
    //                                        SPI2_MISO_P15_0,
    //                                        P15_3);

    // g_cm7_0_manager.motor_rb =
    //     motor_init(MOTOR_TYPE_PWM_ONLY, TCPWM_CH03_P02_4, NC, 50, 500, 1000, 0);

    // g_cm7_0_manager.motor_lb =
    //     motor_init(MOTOR_TYPE_PWM_ONLY, TCPWM_CH12_P01_0, NC, 50, 500, 1000, 0);

    // g_cm7_0_manager.motor_rf =
    //     motor_init(MOTOR_TYPE_PWM_ONLY, TCPWM_CH11_P01_1, NC, 50, 500, 1000, 0);

    // g_cm7_0_manager.motor_lf =
    //     motor_init(MOTOR_TYPE_PWM_ONLY, TCPWM_CH13_P00_3, NC, 50, 500, 1000, 0);

    g_cm7_0_manager.motor_lb =
        motor_init(MOTOR_TYPE_PWM_ONLY, TCPWM_CH03_P02_4, NC, 50, 500, 1000, 0);

    g_cm7_0_manager.motor_lf =
        motor_init(MOTOR_TYPE_PWM_ONLY, TCPWM_CH12_P01_0, NC, 50, 500, 1000, 0);

    g_cm7_0_manager.motor_rb =
        motor_init(MOTOR_TYPE_PWM_ONLY, TCPWM_CH11_P01_1, NC, 50, 500, 1000, 0);

    g_cm7_0_manager.motor_rf =
        motor_init(MOTOR_TYPE_PWM_ONLY, TCPWM_CH13_P00_3, NC, 50, 500, 1000, 0);

    // g_cm7_0_manager.spl06 = spl06_init(P00_5, P01_0, SPL06_DEFAULT_IIC_DELAY);

    device_init(&g_cm7_0_manager);
}

static void system_algo_init_cm7_0(void)
{

    attitude_init(ATTITUDE_EKF);
    attitude_cal();
    tfmini_update(device_get(DEVICE_TFMINI));
    
    // zvel_esti_init(20.0f, 0.1f, 40.0f, 1, 5);
    zvel_esti_init(100.0f, 0.1f, 30.0f, 1, 5);
    rotate_comp_init();
    pilot_init();
    system_test_set_mode(SYSTEM_TEST_MODE_OFF);
}

static void system_pit_init_cm7_0(void)
{
    pit_ms_init(PIT_CH0, 1);    // attitude update
    pit_ms_init(PIT_CH1, 1);    // pilot control loop
    pit_ms_init(PIT_CH2, 5);    // TFmini update
    // pit_ms_init(PIT_CH10, 15);   // target point
    // pit_ms_init(PIT_CH11, 50);  // PMW3901 update
    pit_ms_init(PIT_CH12, 1);   // zvel_esti update
    // pit_ms_init(PIT_CH13, 100); // system test service
    // pit_ms_init(PIT_CH14, 5);
}
