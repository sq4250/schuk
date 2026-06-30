#include "tasks.h"
#include "config.h"
#include "zf_driver_pit.h"
#include "app/state/state.h"
#include "app/car_comm/car_comm.h"
#include "app/gcs_comm/gcs_comm.h"
#include "hal/imu/hal_imu.h"
#include "hal/motor/hal_motor.h"
#include "hal/tof/hal_tof.h"
#include "hal/uart/hal_uart.h"
#include "core/attitude/attitude.h"
#include "core/vert_estimator/vert_estimator.h"
#include "core/perception/perception.h"
#include "core/yaw_estimator/yaw_estimator.h"
#include "app/controller/mixer.h"
#include "app/controller/balance/balance.h"
#include "app/controller/turn/turn.h"
#include "app/controller/height/height.h"
#include <stdio.h>

/* ── CSV 日志: ISR 格式化 → main 循环 printf (避免阻塞控制周期) ── */
volatile uint8 csv_pending;
char csv_line[64];

void tasks_init(void) {
    hal_imu_init(HW_IMU_TYPE);
    hal_tof_init();
    hal_motor_init();
    pit_ms_init(PIT_CH1, 1); 
    uart_init_ch(UART_CH_GCS, HW_GCS_UART_INDEX, HW_GCS_UART_BAUDRATE, HW_GCS_UART_TX, HW_GCS_UART_RX);
    uart_init_ch(UART_CH_CAR, HW_CAR_UART_INDEX, HW_CAR_UART_BAUDRATE, HW_CAR_UART_TX, HW_CAR_UART_RX);
    
    attitude_init();
    vert_estimator_init(0.01f, 0.001f, 4.0f);
    perception_init();
    car_init();
    gcs_init();
    mix_init();

    state_set_flag(0);

    printf("hgt_cm,vel_cm_s\n");
}

void task_flight_control(void) {
    static uint16 telem_div;

    imu_data_t imu = hal_imu_read();   /* 每周期只读一次 */

    /* GCS: arm/disarm */
    {
        gcs_cmd_t cmd = gcs_get_cmd();
        if (cmd.armed  && !state_get_flag()) state_set_flag(1);
        if (!cmd.armed &&  state_get_flag()) state_set_flag(0);
    }

    attitude_update(&imu);

    /* 20Hz 遥测 — 不解锁也发 */
    if (++telem_div >= 50) {
        telem_div = 0;
        attitude_t *att = attitude_get();
        gcs_send(att->roll, att->pitch, att->yaw, 0);
    }

    if (!state_get_flag()) { hal_motor_stop(); return; }

    /* 遥控目标 */
    {
        gcs_cmd_t cmd = gcs_get_cmd();
        bal_set(cmd.pitch, cmd.roll);
        trn_set(cmd.yaw_rate);
        hgt_set(cmd.throttle);
    }

    vert_estimator_tick();

    /* ── CSV 日志: 50Hz, ISR 仅格式化, main 循环输出 ── */
    {
        static uint8 csv_div;
        if (++csv_div >= 20) {
            csv_div = 0;
            csv_pending = snprintf(csv_line, sizeof(csv_line),
                                   "%.2f,%.2f\n",
                                   (double)vert_estimator_position(),
                                   (double)vert_estimator_velocity()) > 0;
        }
    }

    nav_state_t ns = {
        .q      = *(quat_t *)attitude_get()->q,
        .height = vert_estimator_position(),
    };
    yaw_est_update(&ns);
    perception_update(&ns);
    mix_loop(&imu);
}

void tasks_arm(void)   { state_set_flag(1); }
void tasks_disarm(void) { state_set_flag(0); }
