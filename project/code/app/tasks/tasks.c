#include "tasks.h"
#include "math.h"
#include "config.h"
#include "zf_driver_pit.h"
#include "app/state/state.h"
#include "app/car_comm/car_comm.h"
#include "app/gcs_comm/gcs_comm.h"
#include "hal/imu/hal_imu.h"
#include "hal/motor/hal_motor.h"
#include "hal/tof/hal_tof.h"
#include "hal/uart/hal_uart.h"
#include "hal/imgb/hal_imgb.h"
#include "core/attitude/attitude.h"
#include "core/vert_estimator/vert_estimator.h"
#include "core/perception/perception.h"
#include "core/yaw_estimator/yaw_estimator.h"
#include "core/world_estimator/world_estimator.h"
#include "core/ab_vel/ab_vel.h"
#include "app/controller/mixer.h"
#include "app/controller/balance/balance.h"
#include "app/controller/turn/turn.h"
#include "app/controller/height/height.h"
#include "app/test/test.h"
#include "app/bearing/bearing.h"
#include "utils/phys_const.h"
#include <stdio.h>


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

    /* 双摄: 图像板 UART */
    imgb_init(IMGB_CH_A, HW_IMGA_UART, HW_IMGA_BAUD, HW_IMGA_TX, HW_IMGA_RX);
    imgb_init(IMGB_CH_B, HW_IMGB_UART, HW_IMGB_BAUD, HW_IMGB_TX, HW_IMGB_RX);
    imgb_start(IMGB_CH_A);
    imgb_start(IMGB_CH_B);
    
    perception_init();
    bearing_init();
    car_init();
    gcs_init();
    ab_vel_init();
    mix_init();
    test_init();

    state_set_flag(0);
    gcs_param_dirty = 1;

    pit_ms_init(PIT_CH0, 1);   /* 1kHz: 姿态 + predict */
    pit_ms_init(PIT_CH1, 1);   /* 1kHz: 垂直估计 */
    pit_ms_init(PIT_CH2, 1);   /* 1kHz: 控制 */
    pit_ms_init(PIT_CH10, 25); /* 40Hz: α-β 水平速度 */
    pit_ms_init(PIT_CH11, 20); /* 50Hz: GCS / 遥测 */
}

/* ═══════════════════════════════════════════════════════
 *  PIT_CH0 1kHz — IMU + 姿态解算
 * ═══════════════════════════════════════════════════════ */

void task_attitude(void) {
    g_imu = hal_imu_read();
    attitude_update(&g_imu);

    attitude_t *att = attitude_get();
    float gyro[3] = {g_imu.gyro_x, g_imu.gyro_y, g_imu.gyro_z};
    yaw_est_predict(att->q, gyro);
    att->yaw = yaw_est_get() * RAD_TO_DEG_F;
    float acc[3] = {g_imu.accel_x, g_imu.accel_y, g_imu.accel_z};
    world_est_predict(LOOP_DT_1KHZ, att->q, acc, yaw_est_get());

    perception_update(att->q, gcs_param[PID_TARGET_HEIGHT]);
    bearing_update();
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
    if (test_active()) return;
    mix_loop(&g_imu);
}

/* ═══════════════════════════════════════════════════════
 *  PIT_CH10 50Hz — α-β 水平速度
 * ═══════════════════════════════════════════════════════ */

void task_ab_vel(void) {
    ab_vel_update(bearing_vc_fwd(), bearing_vc_left(),
                  bearing_has_v(), LOOP_DT_40HZ);
}

void task_aux(void) {
    gcs_cmd_t cmd = gcs_get_cmd();
    uint8 armed = state_get_flag();

    /* ── 解锁/上锁 ── */
    if (cmd.armed && !armed) {
        test_stop();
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
        hal_imu_sync();
        perception_sync();
    }

    /* ── 测试模式 (阻断飞控) ── */
    if (test_active()) { test_tick(); return; }

    if (armed) {
        /* ── 遥控目标 ── */
        bal_set(cmd.pitch, cmd.roll);
        trn_set(cmd.yaw_rate);
        hgt_set(gcs_param[PID_TARGET_HEIGHT]);
    }

    /* ── TOF 轮询 (无论解锁与否) ── */
    tof_poll_req = 1;

    // {
    //     const drone_world_state_t *ab = ab_vel_get();
    //     printf("%.1f,%.1f,%.1f,%.1f\r\n",
    //         (double)ab->body_vf, (double)ab->body_vl,
    //         (double)bearing_vc_fwd(), (double)bearing_vc_left());
    // }
    {
        printf("%.1f,%.1f\r\n",
            (double)vert_estimator_position(), (double)vert_estimator_velocity());
    }
}

/* ═══════════════════════════════════════════════════════
 *  API
 * ═══════════════════════════════════════════════════════ */

void tasks_arm(void)   { state_set_flag(1); }
void tasks_disarm(void) { state_set_flag(0); }
