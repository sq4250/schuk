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
#include "core/yaw_estimator/yaw_estimator.h"
#include "app/controller/mixer.h"
#include "app/controller/balance/balance.h"
#include "app/controller/turn/turn.h"
#include "app/controller/height/height.h"
#include "app/test/test.h"
#include "app/bearing/bearing.h"
#include "core/beacon_mgr/beacon_mgr.h"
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
    perception_update(att->q, gcs_param[PID_TARGET_HEIGHT]);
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
    /* 非速度梯形波测试直驱电机 → 跳过混控; 速度梯形波走正常控制链 */
    if (test_active() && !test_is_spd_test()) return;
    mix_loop(&g_imu);
}

/*
 * task_aux — 50Hz 辅助任务
 *
 * 三种运行模式, 由 RC 开关 + 测试状态决定:
 *   [正常飞行]  RC=开, 测试=无  → RC 指令经 bal_set 路由到最外层使能环
 *   [纯角度遥控] RC=开, 测试=无  → 上位机关 POS/SPD 环, RC 直写角度参考
 *   [速度梯形波]  RC=关, 测试=SPD → 测试注入梯形速度参考, RC 不干扰
 *
 * 环使能 (gcs_loop_enable) 全程由上位机 CMD_LOOP_ENABLE 控制,
 * 测试模块不越权修改.
 */
void task_aux(void) {
    gcs_cmd_t cmd = gcs_get_cmd();
    uint8 armed = state_get_flag();

    /* ═══════════════════════════════════════════════════
     *  1. 解锁/上锁
     * ═══════════════════════════════════════════════════ */
    if (cmd.armed && !armed) {
        if (!test_is_spd_test()) test_stop();  /* 速度梯形波允许跨解锁存活 */
        vert_estimator_reset();
        state_set_flag(1);
    }
    if (!cmd.armed && armed) {
        state_set_flag(0);
    }

    /* ═══════════════════════════════════════════════════
     *  2. 调参同步 (无论解锁与否)
     * ═══════════════════════════════════════════════════ */
    if (gcs_param_dirty) {
        gcs_param_dirty = 0;
        bal_sync_params();
        trn_sync_params();
        hgt_sync_params();
        hal_imu_sync();
        perception_sync();

        /* 轨迹规划器参数同步 */
        traj_set_v_max(gcs_param[PID_TRAJ_V_MAX]);
        traj_set_accel(gcs_param[PID_TRAJ_A_MAX]);

        /* TD 速度估计参数同步 */
        ab_vel_sync_params();
    }

    /* ═══════════════════════════════════════════════════
     *  3. 轨迹规划 → 车端世界速度指令
     * ═══════════════════════════════════════════════════ */
    {
        static float  origin_n, origin_w;
        static uint8  was_patrol;

        if (cmd.patrol) {
            car_state_t car = car_get();
            if (!was_patrol) {
                origin_n = car.world_x;
                origin_w = car.world_y;
                traj_set_target(origin_n, origin_w,
                    origin_n + gcs_param[PID_TRAJ_TARGET_N],
                    origin_w + gcs_param[PID_TRAJ_TARGET_W]);
            }
            float vn, vw;
            traj_update(0.02f, &vn, &vw);
            car_send_cmd_vel(vn, vw);
        } else if (was_patrol) {
            traj_set_target(0.f, 0.f, 0.f, 0.f);
            car_send_cmd_vel(0.f, 0.f);
        }
        was_patrol = cmd.patrol;
    }

    /* ═══════════════════════════════════════════════════
     *  4. 测试调度
     * ═══════════════════════════════════════════════════ */
    if (test_active()) {
        test_tick();
        if (!test_is_spd_test()) return;
    }

    /* ═══════════════════════════════════════════════════
     *  5. 遥控目标
     * ═══════════════════════════════════════════════════ */
    hgt_set(gcs_param[PID_TARGET_HEIGHT]);
    if (armed && gcs_rc_enable) {
        bal_set(cmd.pitch, cmd.roll);
        trn_set(cmd.yaw_rate);
    }

    /* ═══════════════════════════════════════════════════
     *  6. TOF 轮询 + 诊断
     * ═══════════════════════════════════════════════════ */
    tof_poll_req = 1;

    // {
    //     bal_dbg_t d; bal_get_dbg(&d);
    //     attitude_t *att = attitude_get();
    //     float ffn, ffw, fan, faw;
    //     traj_get_vel_nw(&ffn, &ffw);
    //     traj_get_accel_nw(&fan, &faw);
    //     printf("yaw=%.0f ang=%.1f an=%.1f ph=%d\r\n",
    //            (double)att->yaw, (double)d.angle_ref,
    //            (double)fan, traj_phase());
    // }
    beacon_mgr_print_csv();
}

/* ═══════════════════════════════════════════════════════
 *  API
 * ═══════════════════════════════════════════════════════ */

void tasks_arm(void)   { state_set_flag(1); }
void tasks_disarm(void) { state_set_flag(0); }
