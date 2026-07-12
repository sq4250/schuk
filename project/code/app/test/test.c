#include "test.h"
#include "hal/motor/hal_motor.h"
#include "hal/imu/hal_imu.h"
#include "hal/imgb/hal_imgb.h"
#include "core/attitude/attitude.h"
#include "core/vert_estimator/vert_estimator.h"
#include "core/ab_vel/ab_vel.h"
#include "app/controller/balance/balance.h"
#include "app/gcs_comm/gcs_comm.h"

/* 电机序号: mixer 定义 FL=3, FR=0, BR=1, BL=2 */
static const uint8 s_order[4] = {3,0,1,2};

static uint8  s_type;
static uint8  s_step;
static uint16 s_timer;

/* ── 速度环阶跃测试 ── */
#define SPD_STEP_SIZE  10.0f   /* 速度阶跃 cm/s */
#define SPD_STEP_HOLD  100     /* 每段持续 (task_aux 50Hz → 2s) */
#define SPD_AXIS       0       /* 0=前向(fwd), 1=左向(left), 改这里换方向 */

static float s_spd_fwd, s_spd_left;
static int   s_spd_cnt;

void test_init(void) {
    s_type = TEST_COUNT;
    s_step = 0;
    s_timer = 0;
    s_spd_fwd  = 0;
    s_spd_left = 0;
    s_spd_cnt   = 0;
}

/*
 * 速度环阶跃测试说明:
 *   测试只负责注入速度参考 (bal_set_spd).
 *   环使能 (位置/速度) 由上位机通过 CMD_LOOP_ENABLE 配置,
 *   典型配置: 关位置环 (LOOP_BAL_POS=0), 开速度环 (LOOP_BAL_SPD=1).
 *   测试期间上位机应保持 RC 开关关闭 (CMD_RC_ENABLE=0),
 *   避免 RC 指令与测试抢速度参考.
 */

void test_start(uint8 type) {
    if (s_type != TEST_COUNT) return;
    if (type >= TEST_COUNT) return;
    s_type  = type;
    s_step  = 0;
    s_timer = 0;
    s_spd_fwd  = SPD_STEP_SIZE;
    s_spd_cnt   = 0;
}

void test_stop(void) {
    if (s_type == TEST_SPD_STEP) {
        bal_set_spd(0.0f, 0.0f);  /* 清零速度参考, 避免残留 */
    }
    s_type = TEST_COUNT;
    hal_motor_set_all(0,0,0,0);
}

bool test_active(void) { return s_type != TEST_COUNT; }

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

static void imgb_test_tick(void) {
    if (s_timer++ < 20) return;   /* 20ms 发一次, 别刷屏 */
    s_timer = 0;
    gcs_send_imgb(imgb_online(IMGB_CH_A), imgb_online(IMGB_CH_B));
}

/* ── 速度环阶跃: +15 ↔ -15 交替, 3s/档, 方向由 SPD_AXIS 控制 ── */
static void spd_step_tick(void) {
    s_spd_cnt++;
    if (s_spd_cnt >= SPD_STEP_HOLD) {
        s_spd_cnt = 0;
        if (SPD_AXIS == 0) {
            s_spd_fwd = (s_spd_fwd > 0) ? -SPD_STEP_SIZE : SPD_STEP_SIZE;
        } else {
            s_spd_left = (s_spd_left > 0) ? -SPD_STEP_SIZE : SPD_STEP_SIZE;
        }
    }

    bal_set_spd(s_spd_fwd, s_spd_left);
}

bool  test_is_spd_step(void) { return s_type == TEST_SPD_STEP; }
float test_ab_fwd(void)     { return s_spd_fwd; }  /* 速度目标 */
float test_ab_left(void)    { return s_spd_left; }

void test_tick(void) {
    switch (s_type) {
    case TEST_MOTOR_SEQ: motor_tick(0); break;
    case TEST_MOTOR_ALL: motor_tick(1); break;
    case TEST_TOF:       tof_test_tick(); break;
    case TEST_ATT:       att_test_tick(); break;
    case TEST_IMGB:      imgb_test_tick(); break;
    case TEST_SPD_STEP:   spd_step_tick(); break;
    default: break;
    }
}
