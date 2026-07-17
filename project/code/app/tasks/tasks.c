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
#include "core/tsp/tsp.h"
#include "core/perception/perception.h"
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

    /* ── 5. TOF + 诊断 ── */
    tof_poll_req = 1;
    {
        car_state_t car = car_get();
        bal_dbg_t d; bal_get_dbg(&d);
        attitude_t *att = attitude_get();
        printf("y%03.0f fr%+.1f ca%+.2f cw%+.2f cx%+.0f cy%+.0f pt%d wp%d\r\n",
               (double)att->yaw,
               (double)d.ff_ang,
               (double)car.a_n, (double)car.a_w,
               (double)car.world_x, (double)car.world_y,
               cmd.patrol, cmd.wp_patrol);
    }
}

/* ═══════════════════════════════════════════════════════════════
 *  MODE 3 测试 — 硬编码航点序列, 后续替换为视觉检测输出
 *
 *  数据流:  航点源 → aw_queue → 滑动窗口(3点) → TSP → CMD 0x30 + 0x31
 *  到达检测: 车距窗口首点 < 20cm → 左移窗口 → 补新点 → 重发
 *  终止:    窗口耗尽 → CMD 0x32 自动停车
 *  启停:    上位机 "巡点" 按钮 → CMD 0x3E/0x3F → cmd.wp_patrol
 *
 *  接入视觉: ① 删 s_test_wp  ② ISR 调 aw_push() 填入视觉航点
 * ═══════════════════════════════════════════════════════════════ */

/* ── [测试数据] 与车端 MODE2 相同的 5 点 + 回原点 (cm, NWU) ── */
static const tsp_point_t s_test_wp[] = {
    {121, 50}, {380, 117}, {263, -200}, {428, -228}, {453, -35}, {0, 0},
};
#define TEST_N (sizeof(s_test_wp) / sizeof(s_test_wp[0]))

/* ── 航点队列 (SPSC, 16 槽). 视觉 ISR → aw_push, task_car → aw_pop ── */
#define AW_Q_SIZE 16
#define AW_MASK   (AW_Q_SIZE - 1)

static tsp_point_t g_aw_queue[AW_Q_SIZE];
static uint8 g_aw_head, g_aw_tail;

static uint8 aw_count(void)          { return (g_aw_head - g_aw_tail) & AW_MASK; }
static void  aw_push(tsp_point_t p)  { g_aw_queue[g_aw_head] = p; g_aw_head = (g_aw_head + 1) & AW_MASK; }
static void  aw_pop(void)            { g_aw_tail = (g_aw_tail + 1) & AW_MASK; }
static void  aw_clear(void)          { g_aw_head = g_aw_tail = 0; }
static tsp_point_t aw_peek(uint8 o)  { return g_aw_queue[(g_aw_tail + o) & AW_MASK]; }

/* ═══════════════════════════════════════════════════════════════
 *  task_car — 20Hz 飞机→车通信
 * ═══════════════════════════════════════════════════════════════ */
void task_car(void) {
    car_state_t car = car_get();
    bal_set_car_ff(car.a_n, car.a_w);

    /* ── 测试面板: 加速度直驱 (CMD 0x10) ── */
    test_car_tick();

    /* ═══════════════════════════════════════════════════════
     *  巡点模式 (上位机 "巡点" 按钮 → cmd.wp_patrol)
     * ═══════════════════════════════════════════════════════ */
    {
        gcs_cmd_t cmd = gcs_get_cmd();
        static uint8 was_wp;
        static float s_win[3][2];  /* 滑动窗口 */
        static uint8 s_win_n;       /* 窗口内唯一点数 */
        static bool  s_need_send;
        static uint8 s_cool;        /* 到达检测冷却 */

        if (cmd.wp_patrol) {

            /* ── 启动: 推入测试航点, 清窗口 ── */
            if (!was_wp) {
                aw_clear();
                for (uint8 i = 0; i < TEST_N; i++) aw_push(s_test_wp[i]);  /* [测试] 后续改为视觉推送 */
                memset(s_win, 0, sizeof(s_win));
                s_win_n = 0;
                s_need_send = true;
            }

            /* ── 窗口为空 → 从队列取 3 点 ── */
            if (s_win_n == 0 && aw_count() > 0) {
                for (uint8 i = 0; i < 3 && aw_count() > 0; i++) {
                    tsp_point_t p = aw_peek(0); aw_pop();
                    s_win[i][0] = p.x; s_win[i][1] = p.y;
                    s_win_n++;
                }
                s_need_send = true;
            }

            /* ── 到达检测 (250ms 冷却防误判) ── */
            if (s_cool > 0) { s_cool--; }
            else if (s_win_n > 0) {
                float dx = car.world_x - s_win[0][0];
                float dy = car.world_y - s_win[0][1];
                if (dx * dx + dy * dy < 400.0f) {        /* 20cm 阈值 */

                    /* 窗口左移 */
                    s_win[0][0] = s_win[1][0]; s_win[0][1] = s_win[1][1];
                    s_win[1][0] = s_win[2][0]; s_win[1][1] = s_win[2][1];
                    s_win_n--;

                    /* 补新点 或 Pad 末点 */
                    if (aw_count() > 0) {
                        tsp_point_t p = aw_peek(0); aw_pop();
                        s_win[2][0] = p.x; s_win[2][1] = p.y;
                        s_win_n++;
                    } else if (s_win_n > 0) {
                        s_win[2][0] = s_win[s_win_n - 1][0];
                        s_win[2][1] = s_win[s_win_n - 1][1];
                    } else {
                        s_win[2][0] = 0; s_win[2][1] = 0;
                    }

                    s_need_send = (s_win_n > 0);
                    if (s_win_n == 0) car_send_cmd_stop();  /* 全部到达 → 停车 */
                }
            }

            /* ── 发送窗口 (TSP 排序, 补满 3 点, CMD 0x30+0x31) ── */
            if (s_need_send && s_win_n > 0) {
                float wp[3][2]; memcpy(wp, s_win, sizeof(wp));
                tsp_point_t sorted[3] = {{0}};
                tsp_solve(sorted, (tsp_point_t *)wp, s_win_n, car.world_x, car.world_y);
                for (uint8 i = s_win_n; i < 3; i++) sorted[i] = sorted[s_win_n - 1];
                memcpy(s_win, sorted, sizeof(s_win));
                car_send_cmd_wp(s_win);
                car_send_cmd_start();
                s_need_send = false;
                s_cool = 5;
            }

        } else if (was_wp) {
            /* ── 停巡点: 清队列, 发 CMD 0x32 ── */
            aw_clear();
            memset(s_win, 0, sizeof(s_win));
            s_win_n = 0;
            car_send_cmd_stop();
        }
        was_wp = cmd.wp_patrol;
    }
}

/* ═══════════════════════════════════════════════════════
 *  API
 * ═══════════════════════════════════════════════════════ */

void tasks_arm(void)   { state_set_flag(1); }
void tasks_disarm(void) { state_set_flag(0); }
