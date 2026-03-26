#ifndef _SYSTEM_TEST_H_
#define _SYSTEM_TEST_H_

typedef enum
{
    SYSTEM_TEST_MODE_OFF = 0,
    SYSTEM_TEST_MODE_IMU,
    SYSTEM_TEST_MODE_ATTITUDE,
    SYSTEM_TEST_MODE_BALANCE_STEP,
    SYSTEM_TEST_MODE_TOF,
    SYSTEM_TEST_MODE_ZVEL,
    SYSTEM_TEST_MODE_FLOW
} system_test_mode_t;

void system_test_set_mode(system_test_mode_t mode);
void system_test_service(void);

void system_test_log_imu(void);
void system_test_log_attitude(void);
void system_test_run_balance_step(void);
void system_test_log_tof(void);
void system_test_log_zvel(void);
void system_test_log_flow(void);

#endif
