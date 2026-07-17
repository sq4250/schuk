#include "test.h"
#include "hal/motor/hal_motor.h"
#include "hal/imu/hal_imu.h"
#include "core/attitude/attitude.h"
#include "core/vert_estimator/vert_estimator.h"
#include "app/gcs_comm/gcs_comm.h"
#include "app/car_comm/car_comm.h"
#include "core/trajectory/trajectory.h"

/* 电机序号: mixer 定义 FL=3, FR=0, BR=1, BL=2 */
static const uint8 s_order[4] = {3,0,1,2};

static uint8  s_type;
static uint8  s_step;
static uint16 s_timer;

/* ── TEST_ACCEL_CMD 状态 ── */
static float s_acc_origin_n, s_acc_origin_w;
static bool  s_acc_inited;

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
        car_send_cmd_accel(-2.0f, -2.0f);  /* 世界系制动: 车端投影后 clamp 到 -A_BRAKE_MAX */
        s_acc_inited = false;
    }
    s_type = TEST_COUNT;
    hal_motor_set_all(0,0,0,0);
}

bool test_active(void)  { return s_type != TEST_COUNT; }
bool test_is_car(void)  { return s_type == TEST_ACCEL_CMD; }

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

/* ── TEST_ACCEL_CMD: 梯形速度剖面 → CMD 0x10 直驱车端 (由 task_car 20Hz 调用) ── */
void test_car_tick(void) {
    if (s_type != TEST_ACCEL_CMD) return;

    if (!s_acc_inited) {
        car_state_t car = car_get();
        s_acc_origin_n = car.world_x;
        s_acc_origin_w = car.world_y;
        traj_set_target(s_acc_origin_n, s_acc_origin_w,
            s_acc_origin_n + gcs_param[PID_TRAJ_TARGET_N],
            s_acc_origin_w + gcs_param[PID_TRAJ_TARGET_W]);
        s_acc_inited = true;
    }
    float vn, vw;
    traj_update(0.05f, &vn, &vw);  /* dt=50ms, 20Hz */
    float an, aw;
    traj_get_accel_nw(&an, &aw);
    car_send_cmd_accel(an * 0.01f, aw * 0.01f);  /* cm/s² → m/s² */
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
