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
#include "app/test/test.h"
#include <stdio.h>

volatile uint8 dbg_pending;
volatile uint8 aux_pending;
char dbg_line[64];

static imu_data_t g_imu;

/* ═══════════════════════════════════════════════════════
 *  初始化
 * ═══════════════════════════════════════════════════════ */

void tasks_init(void) {
    hal_motor_init();
    hal_imu_init(HW_IMU_TYPE);
    hal_tof_init();

    uart_init_ch(UART_CH_GCS, HW_GCS_UART_INDEX, HW_GCS_UART_BAUDRATE, HW_GCS_UART_TX, HW_GCS_UART_RX);
    uart_init_ch(UART_CH_CAR, HW_CAR_UART_INDEX, HW_CAR_UART_BAUDRATE, HW_CAR_UART_TX, HW_CAR_UART_RX);

    attitude_init();
    vert_estimator_init(100.0f, 0.01f, 4.0f);
    perception_init();
    car_init();
    gcs_init();
    mix_init();
    test_init();

    state_set_flag(0);
    gcs_param_dirty = 1;

    pit_ms_init(PIT_CH0, 1);   /* 1kHz: 姿态 */
    pit_ms_init(PIT_CH1, 1);   /* 1kHz: 垂直估计 */
    pit_ms_init(PIT_CH2, 1);   /* 1kHz: 控制 */
}

/* ═══════════════════════════════════════════════════════
 *  PIT_CH0 1kHz — IMU + 姿态解算
 * ═══════════════════════════════════════════════════════ */

void task_attitude(void) {
    g_imu = hal_imu_read();
    attitude_update(&g_imu);
}

/* ═══════════════════════════════════════════════════════
 *  PIT_CH1 1kHz — 垂直估计
 * ═══════════════════════════════════════════════════════ */

void task_vert(void) {
    vert_estimator_tick(&g_imu);
}

/* ═══════════════════════════════════════════════════════
 *  PIT_CH2 1kHz — 控制 + 混控输出
 * ═══════════════════════════════════════════════════════ */

void task_control(void) {
    if (!state_get_flag()) {
        hal_motor_stop();
        return;
    }
    mix_loop(&g_imu);
}

/* ═══════════════════════════════════════════════════════
 *  PIT_CH10 50Hz — GCS / 调参 / 感知 / 调试
 * ═══════════════════════════════════════════════════════ */

void task_aux(void) {
    gcs_cmd_t cmd = gcs_get_cmd();
    uint8 armed = state_get_flag();

    /* ── 解锁/上锁 ── */
    if (cmd.armed && !armed) {
        vert_estimator_reset();
        state_set_flag(1);
    }
    if (!cmd.armed && armed) {
        state_set_flag(0);
    }

    /* ── 调参同步 (无论解锁与否) ── */
    if (gcs_param_dirty) {
        gcs_param_dirty = 0;
        bal_sync_params();
        trn_sync_params();
        hgt_sync_params();
    }

    /* ── 测试模式 (阻断飞控) ── */
    {
        int8 t = gcs_get_test();
        if (t == -2) test_stop();
        else if (t >= 0) test_start((uint8)t);
        if (test_active()) { test_tick(); return; }
    }

    if (armed) {
        /* ── 遥控目标 ── */
        bal_set(cmd.pitch, cmd.roll);
        trn_set(cmd.yaw_rate);
        hgt_set(cmd.throttle);

        /* ── 感知 ── */
        nav_state_t ns = {
            .q      = *(quat_t *)attitude_get()->q,
            .height = vert_estimator_position(),
        };
        yaw_est_update(&ns);
        perception_update(&ns);
    }

    /* ── TOF 轮询 (无论解锁与否) ── */
    tof_poll_req = 1;

    /* ── 调试输出 (无论解锁与否) ── */
    dbg_pending = snprintf(dbg_line, sizeof(dbg_line),
                           "%.1f,%.1f,%.3f,%.3f,%.1f,%.3f\r\n",
                           (double)vert_estimator_velocity(),
                           (double)vert_estimator_position(),
                           (double)vert_estimator_f_z_g(),
                           (double)vert_estimator_bias(),
                           (double)vert_estimator_tof_raw_cm(),
                           (double)g_imu.accel_z) > 0;
}

/* ═══════════════════════════════════════════════════════
 *  API
 * ═══════════════════════════════════════════════════════ */

void tasks_arm(void)   { state_set_flag(1); }
void tasks_disarm(void) { state_set_flag(0); }
