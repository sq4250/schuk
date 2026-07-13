#include "test.h"
#include "hal/motor/hal_motor.h"
#include "hal/imu/hal_imu.h"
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
#define POS_STEP_SIZE  15.0f   /* 位置阶跃 cm */
#define POS_STEP_HOLD  200     /* 每段持续 (task_aux 50Hz → 4s) */
#define POS_AXIS       1       /* 0=前向(fwd), 1=左向(left) */

static float s_pos_fwd, s_pos_left;
static int   s_pos_cnt;

void test_init(void) {
    s_type = TEST_COUNT;
    s_step = 0;
    s_timer = 0;
    s_pos_fwd  = 0;
    s_pos_left = 0;
    s_pos_cnt  = 0;
}

/*
 * 位置环阶跃测试说明:
 *   测试只负责注入位置参考 (bal_set_pos).
 *   环使能: 开位置环 (LOOP_BAL_POS=1), 关速度环 (LOOP_BAL_SPD=0) → POS→ANG 直连.
 *   测试期间上位机应保持 RC 开关关闭 (CMD_RC_ENABLE=0).
 */

void test_start(uint8 type) {
    if (s_type != TEST_COUNT) return;
    if (type >= TEST_COUNT) return;
    s_type  = type;
    s_step  = 0;
    s_timer = 0;
    s_pos_fwd  = (POS_AXIS == 0) ? POS_STEP_SIZE : 0;
    s_pos_left = (POS_AXIS == 1) ? POS_STEP_SIZE : 0;
    s_pos_cnt  = 0;
}

void test_stop(void) {
    if (s_type == TEST_SPD_STEP) {
        bal_set_pos(0.0f, 0.0f);  /* 清零位置参考 */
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

/* ── 位置环阶跃: ±20cm 交替, 2s/档, 方向由 POS_AXIS 控制 ── */
static void pos_step_tick(void) {
    s_pos_cnt++;
    if (s_pos_cnt >= POS_STEP_HOLD) {
        s_pos_cnt = 0;
        if (POS_AXIS == 0) {
            s_pos_fwd = (s_pos_fwd > 0) ? -POS_STEP_SIZE : POS_STEP_SIZE;
        } else {
            s_pos_left = (s_pos_left > 0) ? -POS_STEP_SIZE : POS_STEP_SIZE;
        }
    }

    bal_set_pos(s_pos_fwd, s_pos_left);
}

bool  test_is_spd_step(void) { return s_type == TEST_SPD_STEP; }
float test_ab_fwd(void)     { return s_pos_fwd; }
float test_ab_left(void)    { return s_pos_left; }

void test_tick(void) {
    switch (s_type) {
    case TEST_MOTOR_SEQ: motor_tick(0); break;
    case TEST_MOTOR_ALL: motor_tick(1); break;
    case TEST_TOF:       tof_test_tick(); break;
    case TEST_ATT:       att_test_tick(); break;
    case TEST_SPD_STEP:   pos_step_tick(); break;
    default: break;
    }
}
