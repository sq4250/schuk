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
#include "receiver.h"
#include "pilot.h"
#include "test.h"
#include "algo/zvel_esti/zvel_esti.h"
#include "flow_handler.h"
#include "height.h"

static device_manager_t g_cm7_0_manager;
static receiver_t s_console_receiver;

static uart_link_config_t s_log_link_cfg = {
    .uart_index = UART_0,
    .baud_rate = 115200,
    .tx_pin = UART0_TX_P00_1,
    .rx_pin = UART0_RX_P00_0,
};

static void system_msg_init_cm7_0(void);
static void system_device_init_cm7_0(void);
static void system_algo_init_cm7_0(void);
static void system_pit_init_cm7_0(void);

void system_init_cm7_0(void)
{
    system_msg_init_cm7_0();
    system_device_init_cm7_0();
    system_algo_init_cm7_0();
    system_pit_init_cm7_0();
}

static void system_msg_init_cm7_0(void)
{
    receiver_manager_clear();

    g_cm7_0_manager.log_link = data_link_init(uart_link_get_ops(), &s_log_link_cfg);
    printf_redirect_bind(&g_cm7_0_manager.log_link, s_log_link_cfg.uart_index);

    receiver_init(&s_console_receiver, &g_cm7_0_manager.log_link);
    receiver_manager_register(&s_console_receiver);
}

static void system_device_init_cm7_0(void)
{
    g_cm7_0_manager.imu = imu_init(imu660ra_get_ops(), SPI_1,
                                   SPI1_CLK_P12_2, SPI1_MOSI_P12_1,
                                   SPI1_MISO_P12_0, P12_3);
    imu_set_orientation(&g_cm7_0_manager.imu, IMU_AXIS_Y_POS, IMU_AXIS_Z_POS);

    g_cm7_0_manager.tfmini = tfmini_init(P19_0, P19_1, TFMINI_DEFAULT_IIC_DELAY);

    g_cm7_0_manager.pmw3901 = pmw3901_init(SPI_2, SPI2_CLK_P15_2, SPI2_MOSI_P15_1, SPI2_MISO_P15_0, P15_3);

    g_cm7_0_manager.motor_rb =
        motor_init(MOTOR_TYPE_PWM_ONLY, TCPWM_CH03_P02_4, NC, 50, 500, 900, 0);

    g_cm7_0_manager.motor_lb =
        motor_init(MOTOR_TYPE_PWM_ONLY, TCPWM_CH12_P01_0, NC, 50, 500, 900, 0);

    g_cm7_0_manager.motor_rf =
        motor_init(MOTOR_TYPE_PWM_ONLY, TCPWM_CH11_P01_1, NC, 50, 500, 900, 0);

    g_cm7_0_manager.motor_lf =
        motor_init(MOTOR_TYPE_PWM_ONLY, TCPWM_CH13_P00_3, NC, 50, 500, 900, 0);

    device_init(&g_cm7_0_manager);
}

static void system_algo_init_cm7_0(void)
{
    attitude_init(ATTITUDE_EKF);
    attitude_cal();
    tfmini_update(device_get(DEVICE_TFMINI));
    // 光流与 EKF 核心配置参数
    flow_param_t flow_cfg = {
        .scale_pitch    = 0.0025f,   // 前后平移光流换算比例（通过前后摇晃 Pitch 得出）
        .scale_roll     = 0.0021f,   // 左右平移光流换算比例（通过左右摇晃 Roll 得出）
        .delay_s        = 0.015f,    // 延迟时间 (秒)，弥补光流传感器的读取和计算相位延迟
        .dt_ms          = 20,        // 光流模块硬件更新周期 (毫秒)
        .offset_x       = 0.0f,      // 镜头偏离重心的距离 (机身前方为正，单位: 米)
        .offset_y       = 0.0f,      // 镜头偏离重心的距离 (机身左侧为正，单位: 米)
        .offset_z       = 0.0f,      // 镜头偏离重心的下沉距离 (手持摇晃测试时，为避免支点干扰建议填 0)
        .yaw_dir        = FLOW_DIR_POS_Y_FWD, // 镜头安装朝向: 明确指定光流板上的哪根轴指向机头 (Pitch)
        .kf_q_vel       = 2.0f,      // EKF 速度过程噪声。调大增加对光流的跟随，调小增加平滑度
        .kf_q_bias      = 500.0f     // EKF 零偏过程噪声。拉大(如500)能让飞机在地面倾斜时极速消除假漂移
    };
    flow_handler_init(&flow_cfg);
    zvel_esti_init(4.0f, 0.05f, 10.0f, 0.002f, 0.02f);
    pilot_init();
    system_test_set_mode(SYSTEM_TEST_MODE_OFF);
}

static void system_pit_init_cm7_0(void)
{
    pit_ms_init(PIT_CH0, 1); // 姿态解算
    // pit_ms_init(PIT_CH1, 1); // 飞行控制
    pit_ms_init(PIT_CH2, 20); // TOF更新
    pit_ms_init(PIT_CH11, 20);   // 光流更新
    pit_ms_init(PIT_CH10, 2); // Z轴速度估计
    // pit_ms_init(PIT_CH13, 10); // 姿态阶跃测试
    // pit_ms_init(PIT_CH12, 1);  // 光流数据补偿
}
