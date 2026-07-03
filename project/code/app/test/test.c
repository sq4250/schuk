#include "test.h"
#include "hal/motor/hal_motor.h"
#include "app/gcs_comm/gcs_comm.h"

/* 电机序号: mixer 定义 FL=3, FR=0, BR=1, BL=2 — 左前顺时针 */
static const uint8 s_order[4] = {3,0,1,2};

static uint8  s_type;     /* 当前测试类型 */
static uint8  s_step;
static uint16 s_timer;

void test_init(void) {
    s_type = TEST_COUNT;
    s_step = 0;
    s_timer = 0;
}

void test_start(uint8 type) {
    if (s_type != TEST_COUNT) return;   /* 正在运行, 不覆盖 */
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

static void motor_test_tick(void) {
    if (s_step >= 4) { s_type = TEST_COUNT; hal_motor_set_all(0,0,0,0); return; }

    float base = gcs_param[PID_HOVER_DUTY];
    if (base < 0.03f) base = 0.15f;

    float mtr[4] = {0};
    if (s_timer < 800) mtr[s_order[s_step]] = base;

    s_timer++;
    if (s_timer >= 1200) { s_timer = 0; s_step++; }

    hal_motor_set_all(mtr[0], mtr[1], mtr[2], mtr[3]);
}

void test_tick(void) {
    switch (s_type) {
    case TEST_MOTOR: motor_test_tick(); break;
    default: break;
    }
}
