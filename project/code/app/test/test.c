#include "test.h"
#include "hal/motor/hal_motor.h"
#include "hal/imu/hal_imu.h"
#include "hal/imgb/hal_imgb.h"
#define ATTITUDE_IEKF_ACCESS
#include "core/attitude/attitude.h"
#include "core/iekf/iekf.h"
#include "app/gcs_comm/gcs_comm.h"

/* 电机序号: mixer 定义 FL=3, FR=0, BR=1, BL=2 */
static const uint8 s_order[4] = {3,0,1,2};

static uint8  s_type;
static uint8  s_step;
static uint16 s_timer;

void test_init(void) {
    s_type = TEST_COUNT;
    s_step = 0;
    s_timer = 0;
}

void test_start(uint8 type) {
    if (s_type != TEST_COUNT) return;
    if (type >= TEST_COUNT) return;
    s_type  = type;
    s_step  = 0;
    s_timer = 0;
}

void test_stop(void) {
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
    iekf_t *f = attitude_get_iekf();
    gcs_send_tof(iekf_tof_raw(f),
                 iekf_vel_z(f),
                 iekf_height(f),
                 iekf_f_z_g(f));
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

void test_tick(void) {
    switch (s_type) {
    case TEST_MOTOR_SEQ: motor_tick(0); break;
    case TEST_MOTOR_ALL: motor_tick(1); break;
    case TEST_TOF:       tof_test_tick(); break;
    case TEST_ATT:       att_test_tick(); break;
    case TEST_IMGB:      imgb_test_tick(); break;
    default: break;
    }
}
