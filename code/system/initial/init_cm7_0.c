#include "init.h"
#include "attitude.h"
#include "device_manager.h"
#include "motor.h"
#include "zf_driver_pit.h"

#include "printf_redirect.h"
#include "uart_link.h"
#include "receiver.h"
#include "zf_common_debug.h"
#include "pilot.h"
#include "z_velocity_filter.h"
#include "height.h"

static device_manager_t g_cm7_0_manager;
static receiver_t s_debug_receiver;

static uart_link_config_t dbg_cfg = {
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

    g_cm7_0_manager.debug_uart = data_link_init(uart_link_get_ops(), &dbg_cfg);
    printf_redirect_bind(&g_cm7_0_manager.debug_uart);
    debug_info_init();

    receiver_init(&s_debug_receiver, &g_cm7_0_manager.debug_uart);
    receiver_manager_register(&s_debug_receiver);
}

static void system_device_init_cm7_0(void)
{
    g_cm7_0_manager.motor_rb =
        motor_init(MOTOR_TYPE_PWM_ONLY, TCPWM_CH03_P02_4, NC, 50, 500, 800, 0);

    g_cm7_0_manager.motor_lb =
        motor_init(MOTOR_TYPE_PWM_ONLY, TCPWM_CH12_P01_0, NC, 50, 500, 800, 0);

    g_cm7_0_manager.motor_rf =
        motor_init(MOTOR_TYPE_PWM_ONLY, TCPWM_CH11_P01_1, NC, 50, 500, 800, 0);

    g_cm7_0_manager.motor_lf =
        motor_init(MOTOR_TYPE_PWM_ONLY, TCPWM_CH13_P00_3, NC, 50, 500, 800, 0);

    device_init(&g_cm7_0_manager);
}

static void system_algo_init_cm7_0(void)
{
    attitude_set_multicore_mode(true);
    z_velocity_filter_set_multicore_mode(true);
    height_set_multicore_mode(true);
    pilot_init();
}

static void system_pit_init_cm7_0(void)
{
    pit_ms_init(PIT_CH1, 1);
}
