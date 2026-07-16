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
#include "hal/ipc_beacon/ipc_beacon.h"
#include "utils/phys_const.h"
#include <math.h>
#include <stdio.h>


static imu_data_t g_imu;

/* ═══════════════════════════════════════════════════════════════
 *  IPC 写入: M7_0 → M7_1 信标状态 + 车位置
 * ═══════════════════════════════════════════════════════════════ */

static void ipc_beacon_publish(void) {
    ipc_beacon_t data;
    memset(&data, 0, sizeof(data));

    /* ⚠️  单位转换: beacon_mgr 内部用 cm, IPC 全部用 m (SI)。
     *    忘记 ×0.01 导致 NN 看到 100 倍大的坐标 → 输出垃圾动作。
     *    车位置 car.world_x/y 也是 cm → ×0.01 → m。 */
    const beacon_slot_t *slots = beacon_mgr_slots();
    uint8 count = 0;
    for (uint8 k = 0; k < BEACON_COUNT && count < IPC_BEACON_MAX; k++) {
        ipc_beacon_entry_t *e = &data.beacons[count];
        e->world_n  = slots[k].world.x * 0.01f;      /* cm → m */
        e->world_w  = slots[k].world.y * 0.01f;
        e->slot_id  = k;
        e->state    = (slots[k].state == BK_LIT) ? BK_STATE_LIT : BK_STATE_UNVISITED;
        e->in_view  = slots[k].matched;
        e->body_dist = sqrtf(slots[k].proj_body.x * slots[k].proj_body.x
                           + slots[k].proj_body.y * slots[k].proj_body.y) * 0.01f; /* cm → m */
        count++;
    }
    data.beacon_count = count;

    /* ── 当前选中 ── */
    uint8 sel = beacon_mgr_selected();
    data.selected_slot = sel;
    if (sel != 255) {
        // s_target is body coordinate (forward, left, cm)
        // IPC carries body coordinate in meters
        vec2f_t tgt = beacon_mgr_target_body();
        data.target_body_fwd  = tgt.x * 0.01f;
        data.target_body_left = tgt.y * 0.01f;
    }

    /* ── 搜索位置 ── */
    vec2f_t sp = beacon_mgr_search_pos();
    data.search_valid = isfinite(sp.x) && isfinite(sp.y);
    if (data.search_valid) {
        data.search_world_n = sp.x * 0.01f;  /* cm → m */
        data.search_world_w = sp.y * 0.01f;
    }

    /* ── 车位置 (cm → m) ── */
    car_state_t car = car_get();
    data.car_world_n = car.world_x * 0.01f;
    data.car_world_w = car.world_y * 0.01f;

    data.timestamp++;
    ipc_beacon_write(&data);
}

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
    ipc_beacon_init();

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
     *  3. 轨迹规划 — 已迁移至 CM7_1 car_master
     *     (阿克曼小车由 CM7_1 独立管理 vst + NN + 动作发送)
     * ═══════════════════════════════════════════════════ */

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

    /* IPC: M7_0 → M7_1 信标状态 + 车位置 (50Hz) */
    ipc_beacon_publish();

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
    // beacon_mgr_print_csv();  /* 暂时关闭, 调试 CM7_1 输出 */
}

/* ═══════════════════════════════════════════════════════
 *  API
 * ═══════════════════════════════════════════════════════ */

void tasks_arm(void)   { state_set_flag(1); }
void tasks_disarm(void) { state_set_flag(0); }
