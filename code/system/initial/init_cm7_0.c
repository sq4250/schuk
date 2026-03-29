#include "init.h"
#include "attitude.h"
#include "device_manager.h"
#include "motor.h"
#include "imu660ra.h"
#include "tfmini.h"
#include "pmw3901.h"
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
#include "algo/vel_esti/vel_esti.h"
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
    // 全局导航与状态估计核心配置参数
    vel_esti_config_t vel_cfg = {
        .process_noise_z_vel    = 2.0f,      // 加大一点加速度预测信任上限
        .process_noise_z_bias   = 0.01f,     // 正常漂移方差
        .measure_noise_tof      = 0.02f,     // 将 TFmini 测量方差放大 200 倍！强行滤除由于整数跳变引起的 200mm/s 伪激增
        
        .process_noise_xy_vel   = 2.0f,      // 恢复旧版高 Q 值，加快光流速度的收敛（解决回零慢）
        .process_noise_xy_bias  = 0.05f,     // 稍微放大一点偏置噪声，让停止时的姿态误差快速被吸收掉

        .scale_pitch            = 0.0025f,
        .scale_roll             = 0.0025f,
        .delay_s                = 0.015f,
        .dt_ms                  = 10.0f, // 10ms 光流硬件更新周期
        .offset_x               = 0.0f,
        .offset_y               = 0.0f,
        .offset_z               = 0.0f,
        .yaw_dir                = FLOW_DIR_POS_Y_FWD,
        
        .dt_accel               = 0.002f // 2ms 卡尔曼预测周期
    };
    vel_cfg.process_noise_z_bias = 0.04f;
    vel_cfg.measure_noise_tof = 0.01f;
    vel_cfg.dt_tof = 0.005f;
    vel_esti_init(&vel_cfg);
    pilot_init();
    system_test_set_mode(SYSTEM_TEST_MODE_OFF);
}

static void system_pit_init_cm7_0(void)
{
    pit_ms_init(PIT_CH0, 1); // 姿态解算
    // pit_ms_init(PIT_CH1, 1); // 飞行控制
    pit_ms_init(PIT_CH2, 5); // TOF更新 5ms
    pit_ms_init(PIT_CH11, 10); // 光流硬件数据更新 10ms
    pit_ms_init(PIT_CH10, 2); // 全局导航与状态估计 (Z与XY) 2ms
    // pit_ms_init(PIT_CH13, 10); // 姿态阶跃测试
}
