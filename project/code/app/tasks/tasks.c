#include "tasks.h"
#include "math.h"
#include "config.h"
#include "zf_driver_pit.h"
#include "ab_vel.h"
#include "app/state/state.h"
#include "app/car_comm/car_comm.h"
#include "app/gcs_comm/gcs_comm.h"
#include "hal/imu/hal_imu.h"
#include "hal/motor/hal_motor.h"
#include "hal/tof/hal_tof.h"
#include "hal/uart/hal_uart.h"
#include "core/attitude/attitude.h"
#include "core/vert_estimator/vert_estimator.h"
#include "core/trajectory/trajectory.h"
#include "core/perception/perception.h"
#include "core/beacon/beacon_waypoint.h"
#include "core/beacon/beacon_manager.h"
#include "core/beacon/beacon_state.h"
#include "core/yaw_estimator/yaw_estimator.h"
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

    perception_init();   /* R_c2b + imgb 图像板初始化 */
    bearing_init();
    car_init();
    gcs_init();
    ab_vel_init();
    traj_init();
    mix_init();
    test_init();

    state_set_flag(0);

    /* GCS 参数默认值 — 上位机未下发时使用 (与 params.ts 对齐) */
    gcs_param[PID_BAL_SPEED_BW2_FC]         = 25.0f;
    gcs_param[PID_BAL_SPEED_D_ERR_BW2_FC]   = 25.0f;
    gcs_param[PID_BAL_SPEED_PERIOD]         = 20.0f;
    gcs_param[PID_BAL_SPEED_LIMIT]          = 20.0f;
    gcs_param[PID_BAL_SPEED_I_LIMIT]        = 3.0f;
    gcs_param[PID_BAL_SPEED_R_BW2_FC]       = 25.0f;
    gcs_param[PID_BAL_SPEED_R_D_ERR_BW2_FC] = 25.0f;
    gcs_param[PID_BAL_SPEED_R_PERIOD]       = 20.0f;
    gcs_param[PID_BAL_SPEED_R_LIMIT]        = 20.0f;
    gcs_param[PID_BAL_SPEED_R_I_LIMIT]      = 3.0f;
    gcs_param[PID_AB_TD_R_FWD]              = 200.0f;
    gcs_param[PID_AB_TD_H0_FWD]             = 0.05f;
    gcs_param[PID_AB_TD_R_LEFT]             = 200.0f;
    gcs_param[PID_AB_TD_H0_LEFT]            = 0.05f;
    gcs_param[PID_TARGET_HEIGHT]            = 100.0f;
    gcs_param[PID_TRAJ_KFF_ACC]             = 0.0f;

    gcs_param_dirty = 1;

    pit_ms_init(PIT_CH0, 1);   /* 1kHz: 姿态 + yaw + bearing */
    pit_ms_init(PIT_CH1, 1);   /* 1kHz: 垂直估计 */
    pit_ms_init(PIT_CH2, 1);   /* 1kHz: 控制 */
    pit_ms_init(PIT_CH11, 20); /* 50Hz: GCS / 遥测 */
    pit_ms_init(PIT_CH12, 50); /* 20Hz: 车端通信 */
}

/* ═══════════════════════════════════════════════════════
 *  PIT_CH0 1kHz — IMU + 姿态解算
 * ═══════════════════════════════════════════════════════ */

void task_attitude(void) {
    g_imu = hal_imu_read();
    attitude_update(&g_imu);

    attitude_t *att = attitude_get();
    float bx, by, bz;
    attitude_get_gyro_bias(&bx, &by, &bz);
    float gyro[3] = {g_imu.gyro_x - bx, g_imu.gyro_y - by, g_imu.gyro_z - bz};
    yaw_est_predict(att->q, gyro);
    att->yaw = yaw_est_get() * RAD_TO_DEG_F;
    // perception_update(att->q, 160); // 硬编码调好的数值。
    perception_update(att->q, 100);
    bearing_update(gyro);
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
    /* 测试期间跳过混控: 飞机在地面/车上, 不应出力 */
    if (test_active()) return;
    mix_loop(&g_imu);
}

/*
 * task_aux — 50Hz 飞控辅助: 解锁·调参·测试·遥控·TOF·诊断
 */
void task_aux(void) {
    gcs_cmd_t cmd = gcs_get_cmd();
    uint8 armed = state_get_flag();

    /* ── 1. 解锁/上锁 ── */
    if (cmd.armed && !armed) {
        test_stop();
        vert_estimator_reset();
        state_set_flag(1);
    }
    if (!cmd.armed && armed) {
        state_set_flag(0);
    }

    /* ── 2. 调参同步 ── */
    if (gcs_param_dirty) {
        gcs_param_dirty = 0;
        bal_sync_params();
        trn_sync_params();
        hgt_sync_params();
        hal_imu_sync();
        perception_sync();
        traj_set_v_max(gcs_param[PID_TRAJ_V_MAX]);
        traj_set_accel(gcs_param[PID_TRAJ_A_MAX]);
        ab_vel_sync_params();
    }

    /* ── 3. 飞控测试 (车端测试不拦截, 交给 task_car) ── */
    if (test_active() && !test_is_car()) { test_tick(); return; }

    /* ── 4. 遥控目标 ── */
    hgt_set(gcs_param[PID_TARGET_HEIGHT]);
    if (armed && gcs_rc_enable) {
        bal_set(cmd.pitch, cmd.roll);
        trn_set(cmd.yaw_rate);
    }

    /* ── 5. TOF ── */
    tof_poll_req = 1;
}

/* ═══════════════════════════════════════════════════════════════
 *  task_car — 20Hz 飞机→车通信
 *
 *  测试: test_car_tick() → TEST_ACCEL_CMD / TEST_WP_PATROL
 *  巡点: beacon_waypoint (视觉) → CMD 0x30 + 0x31
 *
 *  加速度前馈: 车体轴 → 相对航向旋转 → 飞机机体轴 → bal_set_car_ff
 * ═══════════════════════════════════════════════════════════════ */

/* ── 小车 INS 航向 (task_car 20Hz 写入, bearing 1kHz 读取) ── */
volatile float g_car_theta;
volatile bool  g_car_theta_valid;

void task_car(void) {
    car_state_t car = car_get();

    /* ── 小车 INS 数据共享 ── */
    extern volatile float g_car_n_cm, g_car_w_cm;
    g_car_n_cm = car.world_x;
    g_car_w_cm = car.world_y;

    g_car_theta = car.theta;
    g_car_theta_valid = true;

    /* ── 加速度前馈: 车体轴 → 飞机机体轴 ── */
    {
        float theta_rel = g_car_theta - yaw_est_get();   /* θ_car − θ_plane */
        float c_rel = cosf(theta_rel), s_rel = sinf(theta_rel);
        float a_plane_fwd = car.a_fwd * c_rel - car.a_lat * s_rel;
        float a_plane_lat = car.a_fwd * s_rel + car.a_lat * c_rel;
        bal_set_car_ff(a_plane_fwd, a_plane_lat);
    }

    extern bk_shared_t g_bk;
    g_bk.car_world_n = car.world_x * 0.01f;
    g_bk.car_world_w = car.world_y * 0.01f;
    waypoint_gen_set_car(car.world_x, car.world_y);

    test_car_tick();

    /* ── 开车 (上位机 "开车" 按钮 → MODE 4 本地TSP) ── */
    {
        gcs_cmd_t cmd = gcs_get_cmd();
        static uint8 was_patrol;

        if (cmd.patrol && !test_active() && !cmd.wp_patrol) {
            if (!was_patrol) car_send_cmd_start();
        } else if (was_patrol) {
            car_send_cmd_stop();
        }
        was_patrol = cmd.patrol;
    }

    /* ── 巡点 (上位机 "巡点" 按钮 → 视觉航点) ── */
    {
        gcs_cmd_t cmd = gcs_get_cmd();
        static uint8 was_wp;
        static float s_last[3][2];

        if (cmd.wp_patrol && !test_active() && !cmd.patrol) {
            waypoint_t wp[3];
            waypoint_gen_window(wp);
            float fwp[3][2];
            for (int i = 0; i < 3; i++) { fwp[i][0] = wp[i].x * 100.0f; fwp[i][1] = wp[i].y * 100.0f; }

            if (!was_wp || memcmp(fwp, s_last, sizeof(fwp)) != 0) {
                memcpy(s_last, fwp, sizeof(fwp));
                car_send_cmd_wp(fwp);
                car_send_cmd_start();
            }
        } else if (was_wp) {
            memset(s_last, 0, sizeof(s_last));
            car_send_cmd_stop();
        }
        was_wp = cmd.wp_patrol;
    }

    /* ── 调试打印: 每帧输出 ── */
    // printf("INS(%.0f,%.0f) yaw(%.1f) H:%.1f\r\n",
    //        (double)car.world_x, (double)car.world_y,
    //        (double)(car.theta * 57.29578f),
    //        (double)vert_estimator_position());
}

/* ═══════════════════════════════════════════════════════
 *  API
 * ═══════════════════════════════════════════════════════ */

void tasks_arm(void)   { state_set_flag(1); }
void tasks_disarm(void) { state_set_flag(0); }
