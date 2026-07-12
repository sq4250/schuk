#pragma once
#include "zf_common_typedef.h"

/* 测试类型 */
enum { TEST_MOTOR_SEQ = 0, TEST_TOF, TEST_ATT, TEST_MOTOR_ALL, TEST_IMGB,
       TEST_SPD_STEP, TEST_COUNT };

void test_init(void);
void test_start(uint8 type);   /* GCS 触发指定测试 */
void test_stop(void);          /* 中止当前测试 */
bool test_active(void);        /* 测试进行中? */
void test_tick(void);          /* 1kHz 调用 */

/* AB 阶跃测试: 合成位置信号 */
bool  test_is_spd_step(void);
float test_ab_fwd(void);
float test_ab_left(void);
