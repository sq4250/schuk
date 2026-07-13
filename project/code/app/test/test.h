#pragma once
#include "zf_common_typedef.h"

/* 测试类型 */
enum { TEST_MOTOR_SEQ = 0, TEST_TOF, TEST_ATT, TEST_MOTOR_ALL,
       TEST_SPD_TRAP, TEST_COUNT };

void test_init(void);
void test_start(uint8 type);
void test_stop(void);
bool test_active(void);
void test_tick(void);

bool  test_is_spd_test(void);
float test_ab_fwd(void);
float test_ab_left(void);
