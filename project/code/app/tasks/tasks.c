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
    uart_init_ch(UART_CH_GCS, HW_GCS_UART_INDEX, HW_GCS_UART_BAUDRATE, HW_GCS_UART_TX, HW_GCS_UART_RX);
    uart_init_ch(UART_CH_CAR, HW_CAR_UART_INDEX, HW_CAR_UART_BAUDRATE, HW_CAR_UART_TX, HW_CAR_UART_RX);

    attitude_init();
    vert_estimator_init(200.0f, 0.01f, 4.0f);
    perception_init();
    car_init();
    gcs_init();
    mix_init();

    state_set_flag(0);

    printf("n,hgt_cm,vel_cm_s,raw_cm,inl,bias\n");

    pit_ms_init(PIT_CH1, 1);   /* ── 最后启动 1kHz ISR, 避免预初始化竞态 ── */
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

#if 0 /* ── 20Hz 姿态遥测 (调试高度时关闭) ── */
    if (++telem_div >= 50) {
        telem_div = 0;
        attitude_t *att = attitude_get();
        gcs_send(att->roll, att->pitch, att->yaw, 0);
    }
#endif

    /* ── 垂直估计器 & CSV 日志: 不解锁也跑, 保持 bias 收敛 ── */
    vert_estimator_tick();
    {
        static uint16 csv_seq;
        static uint8  csv_div;
        if (++csv_div >= 20) {
            csv_div = 0;
            csv_pending = snprintf(csv_line, sizeof(csv_line),
                                   "%u,%.2f,%.2f,%.1f,%u,%.2f\n",
                                   csv_seq++,
                                   (double)vert_estimator_position(),
                                   (double)vert_estimator_velocity(),
                                   (double)vert_estimator_tof_raw_cm(),
                                   (unsigned)vert_estimator_tof_n_inl(),
                                   (double)vert_estimator_bias()) > 0;
        }
    }

    if (!state_get_flag()) { hal_motor_stop(); return; }

    /* 遥控目标 */
    {
        gcs_cmd_t cmd = gcs_get_cmd();
        bal_set(cmd.pitch, cmd.roll);
        trn_set(cmd.yaw_rate);
        hgt_set(cmd.throttle);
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
