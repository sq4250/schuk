#pragma once
#include "zf_common_typedef.h"

/* 测试类型 */
enum { TEST_MOTOR_SEQ = 0, TEST_TOF, TEST_ATT, TEST_MOTOR_ALL,
       TEST_ACCEL_CMD, TEST_WP_PATROL, TEST_COUNT };

/* ── 20Hz 车端通信测试 ── */
void test_car_tick(void);

/* ── 50Hz 飞控测试 ── */
void test_init(void);
void test_start(uint8 type);
void test_stop(void);
bool test_active(void);
bool test_is_car(void);   /* 车端测试 (ACCEL_CMD) — task_aux 不拦截 */
void test_tick(void);
