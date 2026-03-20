#ifndef _SYSTEM_TEST_H_
#define _SYSTEM_TEST_H_

#include "zf_common_headfile.h"
#include "motor.h"

// CM7_0主测试
void test_system(void);

// CM7_1测试响应
void test_system_cm7_1_response(void);

// 共享内存测试
void test_shared_memory_cm7_0(void);
void test_shared_memory_cm7_1(void);

#endif