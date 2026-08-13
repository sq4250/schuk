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
#include "app/est/attitude/attitude.h"
#include "app/est/vvel/vvel.h"
#include "app/est/hvel/hvel.h"
#include "core/perception/perception.h"
#include "core/perception/perception_frame.h"
#include "core/beacon/beacon_waypoint.h"
#include "core/beacon/beacon_manager.h"
#include "core/beacon/beacon_state.h"
#include "core/image/projection.h"
#include "app/controller/mixer.h"
#include "app/controller/balance/balance.h"
#include "app/controller/turn/turn.h"
#include "app/controller/height/height.h"
#include "app/test/test.h"
#include "utils/phys_const.h"
#include <stdio.h>
#include <string.h>

static imu_data_t g_imu;

/* ── 跨 ISR: 小车 INS ── */
volatile float g_car_theta_rad;
volatile bool  g_car_theta_valid;
volatile float g_car_n_cm, g_car_w_cm;

static const float V_YAW_OFF_RAD = V_YAW_OFFSET_DEG * (PI_F / 180.0f);

static float wrap_pi(float a) {
    while (a >  PI_F) a -= 2.0f * PI_F;
    while (a < -PI_F) a += 2.0f * PI_F;
    return a;
}

/* ═══════════════════════════════════════════════════════════════
 *  初始化
 * ═══════════════════════════════════════════════════════════════ */

void tasks_init(void) {
    hal_motor_init();
    hal_imu_init(HW_IMU_TYPE);
    hal_tof_init();

    uart_init_ch(UART_CH_GCS, HW_GCS_UART_INDEX, HW_GCS_UART_BAUDRATE, HW_GCS_UART_TX, HW_GCS_UART_RX);
    uart_init_ch(UART_CH_CAR, HW_CAR_UART_INDEX, HW_CAR_UART_BAUDRATE, HW_CAR_UART_TX, HW_CAR_UART_RX);

    attitude_init();
    vvel_init(100.0f, 0.01f, 4.0f);
    perception_init();
    beacon_mgr_init();
    bk_state_init();

    car_init();
    gcs_init();

    hvel_init();
    mix_init();
    test_init();

    state_set_flag(0);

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

    gcs_param_dirty = 1;

    pit_ms_init(PIT_CH0,  1);   /* 1kHz: 状态估计 (姿态+垂直)  */
    pit_ms_init(PIT_CH1,  5);   /* 200Hz: 视觉管线              */
    pit_ms_init(PIT_CH2,  1);   /* 1kHz: 控制+混控              */
    pit_ms_init(PIT_CH11, 20);  /* 50Hz: 辅助/遥测              */
    pit_ms_init(PIT_CH12, 50);  /* 20Hz: 车端通信               */
}

/* ═══════════════════════════════════════════════════════════════
 *  task_est — 1kHz 纯估计
 *
 *  IMU → Mahony roll/pitch → yaw KF predict → 垂直 KF
 *  全数学管线, 无视觉分支
 * ═══════════════════════════════════════════════════════════════ */

void task_est(void) {
    g_imu = hal_imu_read();

    attitude_update(&g_imu);
    attitude_yaw_predict(&g_imu);
    vvel_tick(&g_imu);

    attitude_get()->yaw_rel_rad = attitude_get()->yaw_rad - g_car_theta_rad;

    hvel_tick();
}

/* ═══════════════════════════════════════════════════════════════
 *  task_vis — 200Hz 视觉管线
 *
 *  图像→感知→航向修正→速度→信标→g_bk
 *  无帧时快速退出
 * ═══════════════════════════════════════════════════════════════ */

/* rel 下发降频系数: 实际下发率 = 相机帧率 / REL_SEND_DIV (相机帧率由图像板决定, 按需调) */
#define REL_SEND_DIV  5

void task_vis(void) {
    vision_pixel_t raw;
    if (!perception_poll_ch(IMGB_CH_A, &raw)) return;

    perception_frame_t f = perception_process_frame(&raw,
        attitude_get()->q, vvel_position());

    if (f.v_found) {
        float alpha = atan2f(f.v_dir_left, f.v_dir_fwd);
        if (g_car_theta_valid) {
            attitude_yaw_correct(wrap_pi(g_car_theta_rad + V_YAW_OFF_RAD - alpha));
        }

        hvel_update(f.v_fwd_cm, f.v_left_cm);

        /* ── circles 相对小车方向距离 → 下发多个 (可行性验证) ──
         *   降频: 每 REL_SEND_DIV 帧下发一次, 避免 200Hz 视觉管线顶满串口 */
        if (f.c_count > 0) {
            static uint8 rel_div = 0;
            if (++rel_div >= REL_SEND_DIV) {
                rel_div = 0;
                float dist[IMG_MAX_CIRCLES], bearing[IMG_MAX_CIRCLES];
                float hf = -f.v_dir_fwd, hl = -f.v_dir_left;   /* 车头 = -dir */
                for (uint8 i = 0; i < f.c_count; i++) {
                    float dx = f.c_fwd_cm[i] - f.v_fwd_cm;
                    float dy = f.c_left_cm[i] - f.v_left_cm;
                    dist[i] = sqrtf(dx * dx + dy * dy);
                    bearing[i] = atan2f(hf * dy - hl * dx, hf * dx + hl * dy);
                }
                car_send_cmd_rel(dist, bearing, f.c_count);
            }
        }

        /* 信标匹配:
         *   车世界(INS) + V偏移(视觉) → 飞机世界
         *   信标world → 世界相对车 → leveled系 → +V → 信标在飞机ground系 → cam → pixel */
        beacon_mgr_update(raw.circles, (uint8)raw.circle_count,
                          g_car_n_cm, g_car_w_cm,
                          f.v_fwd_cm, f.v_left_cm,
                          vvel_position(),
                          attitude_get()->yaw_rad,
                          attitude_get()->q,
                          perception_get_R_c2b(IMGB_CH_A),
                          perception_get_p_cam(IMGB_CH_A));

        /* 下发 g_bk (先于可视化, 避免 uart_write 阻塞延迟) */
        {
            const beacon_slot_t *slots = beacon_mgr_slots();
            extern bk_shared_t g_bk;
            g_bk.beacon_count = BEACON_COUNT;
            for (uint8 i = 0; i < BEACON_COUNT; i++) {
                g_bk.beacons[i].world_n   = slots[i].world.x;
                g_bk.beacons[i].world_w   = slots[i].world.y;
                g_bk.beacons[i].state     = (slots[i].state == BK_LIT) ? BK_ST_LIT : BK_ST_UNVISITED;
                g_bk.beacons[i].in_view   = slots[i].matched;
                g_bk.beacons[i].explored  = slots[i].explored;
                g_bk.beacons[i].matched_n = slots[i].matched_nw[0];
                g_bk.beacons[i].matched_w = slots[i].matched_nw[1];
                g_bk.beacons[i].slot_id   = i;
                g_bk.beacons[i].hidden    = false;
            }
            g_bk.stamp++;
        }

        /* ── 测试: 发送期望信标位置到图像板叠加显示 (低优先级, uart_write 阻塞 ~1ms) ── */
        {
            vec2i16_t proj[BEACON_COUNT];
            uint8 m = 0;
            for (uint8 i = 0; i < BEACON_COUNT && m < BEACON_COUNT; i++) {
                const float *p = beacon_mgr_proj_px(i);
                if (p[0] > -900.0f) {  /* 有效投影 (sentinel = -999) */
                    float abs_px = p[0] + CAM_CX;
                    float abs_py = p[1] + CAM_CY;
                    if (abs_px >= 0 && abs_px < CAM_IMG_W &&
                        abs_py >= 0 && abs_py < CAM_IMG_H) {
                        proj[m].x = (int16)abs_px;
                        proj[m].y = (int16)abs_py;
                        m++;
                    }
                }
            }
            if (m > 0) {
                imgb_send_beacon_px(IMGB_CH_A, proj, m);
            }
        }
    }
}

/* ═══════════════════════════════════════════════════════════════
 *  task_ctrl — 1kHz 控制+混控
 * ═══════════════════════════════════════════════════════════════ */

void task_ctrl(void) {
    if (test_active()) return;
    mix_loop(&g_imu);
}

/* ═══════════════════════════════════════════════════════════════
 *  task_aux — 50Hz: 解锁·调参·测试·遥控·TOF
 * ═══════════════════════════════════════════════════════════════ */

void task_aux(void) {
    gcs_cmd_t cmd = gcs_get_cmd();
    uint8 armed = state_get_flag();

    if (cmd.armed && !armed) {
        test_stop();
        vvel_reset();
        state_set_flag(1);
    }
    if (!cmd.armed && armed) {
        state_set_flag(0);
    }

    if (gcs_param_dirty) {
        gcs_param_dirty = 0;
        bal_sync_params();
        trn_sync_params();
        hgt_sync_params();
        hal_imu_sync();
        perception_sync();
        hvel_sync_params();
    }

    if (test_active() && !test_is_car()) { test_tick(); return; }

    hgt_set(gcs_param[PID_TARGET_HEIGHT]);
    if (armed && gcs_rc_enable) {
        bal_set(cmd.pitch, cmd.roll);
        trn_set(cmd.yaw_rate);
    }

    tof_poll_req = 1;
}

/* ═══════════════════════════════════════════════════════════════
 *  task_car — 20Hz 车端通信
 * ═══════════════════════════════════════════════════════════════ */

void task_car(void) {
    car_state_t car = car_get();

    g_car_n_cm = car.world_x;
    g_car_w_cm = car.world_y;
    g_car_theta_rad = car.theta;
    g_car_theta_valid = true;

    /* 加速度前馈: 车体轴 → 飞机机体轴 (相对航向旋转) */
    {
        float rel = -attitude_get()->yaw_rel_rad;
        float c = cosf(rel), s = sinf(rel);
        bal_set_ang_ff(car.a_fwd * c - car.a_lat * s,
                       car.a_fwd * s + car.a_lat * c);
    }

    test_car_tick();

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

    {
        gcs_cmd_t cmd = gcs_get_cmd();
        static uint8 was_wp;

        if (!test_active() && !cmd.patrol) {
            uint8 slot_ids[BEACON_COUNT];
            uint8 n = waypoint_gen_all(slot_ids);
            car_send_cmd_wp(slot_ids, n);
            if (!was_wp) car_send_cmd_start();
        } else if (was_wp) {
            car_send_cmd_stop();
        }
        was_wp = !test_active() && !cmd.patrol;
    }

}

void tasks_arm(void)   { state_set_flag(1); }
void tasks_disarm(void) { state_set_flag(0); }
