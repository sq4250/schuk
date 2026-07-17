#include "test.h"
#include "config.h"
#include "hal/motor/hal_motor.h"
#include "hal/imu/hal_imu.h"
#include "core/attitude/attitude.h"
#include "core/vert_estimator/vert_estimator.h"
#include "app/gcs_comm/gcs_comm.h"
#include "app/car_comm/car_comm.h"
#include "core/trajectory/trajectory.h"
#include "core/tsp/tsp.h"

/* 电机序号: mixer 定义 FL=3, FR=0, BR=1, BL=2 */
static const uint8 s_order[4] = {3,0,1,2};

static uint8  s_type;
static uint8  s_step;
static uint16 s_timer;

/* ── TEST_ACCEL_CMD 状态 ── */
static float s_acc_origin_n, s_acc_origin_w;
static bool  s_acc_inited;

/* ── TEST_WP_PATROL 前向声明 (test_stop 引用) ── */
static void tw_clr(void);
static uint8 s_tw_n;
static bool  s_tw_inited;

void test_init(void) {
    s_type = TEST_COUNT;
    s_step = 0;
    s_timer = 0;
}

void test_start(uint8 type) {
    if (s_type != TEST_COUNT) return;
    if (type >= TEST_COUNT) return;
    s_type       = type;
    s_step       = 0;
    s_timer      = 0;
    s_acc_inited = false;
}

void test_stop(void) {
    if (s_type == TEST_ACCEL_CMD) {
        traj_set_target(0.f, 0.f, 0.f, 0.f);
        car_send_cmd_accel(-2.0f, -2.0f);
        s_acc_inited = false;
    }
    if (s_type == TEST_WP_PATROL) {
        tw_clr(); s_tw_n = 0; s_tw_inited = false;
        car_send_cmd_stop();
    }
    s_type = TEST_COUNT;
    hal_motor_set_all(0,0,0,0);
}

bool test_active(void)  { return s_type != TEST_COUNT; }
bool test_is_car(void)  { return s_type == TEST_ACCEL_CMD || s_type == TEST_WP_PATROL; }

static void motor_tick(uint8 all) {
    float duty = gcs_param[PID_HOVER_DUTY];
    if (duty < 0.03f) duty = 0.15f;

    float mtr[4] = {0};
    if (all) {
        if (s_timer < 50) mtr[0] = mtr[1] = mtr[2] = mtr[3] = duty;
    } else {
        if (s_timer < 50) mtr[s_order[s_step]] = duty;
    }
    s_timer++;
    if (s_timer >= 75) { s_timer = 0; s_step++; if (s_step >= 4) s_step = 0; }

    hal_motor_set_all(mtr[0], mtr[1], mtr[2], mtr[3]);
}

static void tof_test_tick(void) {
    gcs_send_tof(vert_estimator_tof_raw_cm(),
                 vert_estimator_velocity(),
                 vert_estimator_position(),
                 vert_estimator_f_z_g());
}

static void att_test_tick(void) {
    imu_data_t imu = hal_imu_read();
    if (!imu.ok) return;
    attitude_t *att = attitude_get();
    gcs_send_att(att->roll, att->pitch, att->yaw,
                 imu.accel_x, imu.accel_y, imu.accel_z,
                 imu.gyro_x,  imu.gyro_y,  imu.gyro_z);
}

/* ── TEST_ACCEL_CMD: 梯形速度剖面 → CMD 0x10 直驱 ── */
static void test_accel_tick(void) {
    car_state_t car = car_get();
    if (!s_acc_inited) {
        s_acc_origin_n = car.world_x; s_acc_origin_w = car.world_y;
        traj_set_target(s_acc_origin_n, s_acc_origin_w,
            s_acc_origin_n + gcs_param[PID_TRAJ_TARGET_N],
            s_acc_origin_w + gcs_param[PID_TRAJ_TARGET_W]);
        s_acc_inited = true;
    }
    float vn, vw; traj_update(0.05f, &vn, &vw);
    float an, aw; traj_get_accel_nw(&an, &aw);
    car_send_cmd_accel(an * 0.01f, aw * 0.01f);
}

/* ── TEST_WP_PATROL: 固定点序列 → 滑动窗口 → CMD 0x30,0x31 ── */
#define TW_Q 16
#define TW_M (TW_Q - 1)
static tsp_point_t s_tw_q[TW_Q];
static uint8 s_tw_h, s_tw_t;
static uint8 tw_cnt(void)           { return (s_tw_h - s_tw_t) & TW_M; }
static void  tw_psh(tsp_point_t p)  { s_tw_q[s_tw_h] = p; s_tw_h = (s_tw_h + 1) & TW_M; }
static tsp_point_t tw_pop(void)     { tsp_point_t p = s_tw_q[s_tw_t]; s_tw_t = (s_tw_t + 1) & TW_M; return p; }
static void  tw_clr(void)           { s_tw_h = s_tw_t = 0; }

static const tsp_point_t s_tw_wp[] = {
    {BEACON_0_N, BEACON_0_W},
    {BEACON_1_N, BEACON_1_W},
    {BEACON_2_N, BEACON_2_W},
    {BEACON_3_N, BEACON_3_W},
    {BEACON_4_N, BEACON_4_W},
    {0, 0},
};
#define TW_N (sizeof(s_tw_wp) / sizeof(s_tw_wp[0]))

static float  s_tw_win[3][2];
static bool   s_tw_need;
static uint8  s_tw_cool;

static void test_wp_tick(void) {
    car_state_t car = car_get();

    if (!s_tw_inited) {
        tw_clr();
        for (uint8 i = 0; i < TW_N; i++) tw_psh(s_tw_wp[i]);
        memset(s_tw_win, 0, sizeof(s_tw_win));
        s_tw_n = 0; s_tw_need = true; s_tw_inited = true;
    }

    if (s_tw_n == 0 && tw_cnt() > 0) {
        for (uint8 i = 0; i < 3 && tw_cnt() > 0; i++) {
            tsp_point_t p = tw_pop();
            s_tw_win[i][0] = p.x; s_tw_win[i][1] = p.y; s_tw_n++;
        }
        s_tw_need = true;
    }

    if (s_tw_cool > 0) { s_tw_cool--; }
    else if (s_tw_n > 0) {
        float dx = car.world_x - s_tw_win[0][0], dy = car.world_y - s_tw_win[0][1];
        if (dx*dx + dy*dy < 400.0f) {
            s_tw_win[0][0]=s_tw_win[1][0]; s_tw_win[0][1]=s_tw_win[1][1];
            s_tw_win[1][0]=s_tw_win[2][0]; s_tw_win[1][1]=s_tw_win[2][1];
            s_tw_n--;
            if (tw_cnt() > 0) {
                tsp_point_t p = tw_pop(); s_tw_win[2][0]=p.x; s_tw_win[2][1]=p.y; s_tw_n++;
            } else if (s_tw_n > 0) {
                s_tw_win[2][0]=s_tw_win[s_tw_n-1][0]; s_tw_win[2][1]=s_tw_win[s_tw_n-1][1];
            }
            s_tw_need = (s_tw_n > 0);
            if (s_tw_n == 0) car_send_cmd_stop();
        }
    }

    if (s_tw_need && s_tw_n > 0) {
        tsp_point_t sorted[3] = {{0}};
        tsp_solve(sorted, (tsp_point_t *)s_tw_win, s_tw_n, car.world_x, car.world_y);
        for (uint8 i = s_tw_n; i < 3; i++) sorted[i] = sorted[s_tw_n-1];
        memcpy(s_tw_win, sorted, sizeof(s_tw_win));
        car_send_cmd_wp(s_tw_win); car_send_cmd_start();
        s_tw_need = false; s_tw_cool = 5;
    }

    /* debug: 0.5s */
    {
        static uint32 tick;
        if (++tick >= 10) { tick = 0;
            float dx = car.world_x - s_tw_win[0][0], dy = car.world_y - s_tw_win[0][1];
            printf("TW:%d INS(%.0f,%.0f) dst%.0f win(%.0f,%.0f)(%.0f,%.0f)(%.0f,%.0f)\r\n",
                   (int)s_tw_n,
                   (double)car.world_x, (double)car.world_y,
                   (double)sqrtf(dx*dx + dy*dy),
                   (double)s_tw_win[0][0], (double)s_tw_win[0][1],
                   (double)s_tw_win[1][0], (double)s_tw_win[1][1],
                   (double)s_tw_win[2][0], (double)s_tw_win[2][1]);
        }
    }
}

void test_car_tick(void) {
    if (s_type == TEST_ACCEL_CMD) test_accel_tick();
    if (s_type == TEST_WP_PATROL) test_wp_tick();
}

/* ── 50Hz 飞控测试 (motor/TOF/att, 不包含 car 通信) ── */
void test_tick(void) {
    switch (s_type) {
    case TEST_MOTOR_SEQ: motor_tick(0); break;
    case TEST_MOTOR_ALL: motor_tick(1); break;
    case TEST_TOF:       tof_test_tick(); break;
    case TEST_ATT:       att_test_tick(); break;
    default: break;
    }
}
