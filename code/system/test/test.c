#include "test.h"

#include "attitude.h"
#include "balance.h"
#include "algo/zvel_esti/zvel_esti.h"
#include "device_manager.h"
#include "system/log/system_log.h"
#include "vl53l0x.h"

#define SYSTEM_TEST_SERVICE_PERIOD_MS     (10U)
#define SYSTEM_TEST_STEP_HOLD_MS          (10000U)
#define SYSTEM_TEST_STEP_PHASE_TICKS      (SYSTEM_TEST_STEP_HOLD_MS / SYSTEM_TEST_SERVICE_PERIOD_MS)
#define SYSTEM_TEST_STEP_ANGLE_DEG        (15.0f)

static system_test_mode_t s_system_test_mode = SYSTEM_TEST_MODE_OFF;
static uint32 s_balance_step_tick = 0U;
static uint32 s_balance_step_phase = 0U;

void system_test_set_mode(system_test_mode_t mode)
{
    if (mode != s_system_test_mode)
    {
        s_balance_step_tick = 0U;
        s_balance_step_phase = 0U;
        balance_set_speed_target(0.0f, 0.0f);
        balance_set_target(0.0f, 0.0f);
    }

    s_system_test_mode = mode;
}

void system_test_service(void)
{
    switch (s_system_test_mode)
    {
    case SYSTEM_TEST_MODE_OFF:
        break;
    case SYSTEM_TEST_MODE_IMU:
        system_test_log_imu();
        break;
    case SYSTEM_TEST_MODE_ATTITUDE:
        system_test_log_attitude();
        break;
    case SYSTEM_TEST_MODE_BALANCE_STEP:
        system_test_run_balance_step();
        break;
    case SYSTEM_TEST_MODE_TOF:
        system_test_log_tof();
        break;
    case SYSTEM_TEST_MODE_ZVEL:
        system_test_log_zvel();
        break;
    case SYSTEM_TEST_MODE_FLOW:
        system_test_log_flow();
        break;
    default:
        break;
    }
}

void system_test_log_imu(void)
{
    imu_data_t imu_data = attitude_get_imu_data();

    system_log_printf("%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\r\n",
                      imu_data.gyro_x,
                      imu_data.gyro_y,
                      imu_data.gyro_z,
                      imu_data.accel_x,
                      imu_data.accel_y,
                      imu_data.accel_z);
}

void system_test_log_attitude(void)
{
    system_log_printf("%.2f,%.2f,%.2f\r\n",
                      attitude_get_roll(),
                      attitude_get_pitch(),
                      attitude_get_yaw());
}

void system_test_run_balance_step(void)
{
    float target_pitch = 0.0f;

    switch (s_balance_step_phase)
    {
    case 0U:
        target_pitch = 0.0f;
        break;
    case 1U:
        target_pitch = SYSTEM_TEST_STEP_ANGLE_DEG;
        break;
    case 2U:
        target_pitch = 0.0f;
        break;
    case 3U:
        target_pitch = -SYSTEM_TEST_STEP_ANGLE_DEG;
        break;
    default:
        target_pitch = 0.0f;
        break;
    }

    balance_set_speed_target(0.0f, 0.0f);
    balance_set_target(target_pitch, 0.0f);

    system_log_printf("%.2f,%.2f\r\n",
                      target_pitch,
                      attitude_get_pitch());

    s_balance_step_tick++;
    if (s_balance_step_tick >= SYSTEM_TEST_STEP_PHASE_TICKS)
    {
        s_balance_step_tick = 0U;
        s_balance_step_phase = (s_balance_step_phase + 1U) % 4U;
    }
}

void system_test_log_tof(void)
{
    device_handle_t *tof_handle = device_get(DEVICE_VL53L0X);
    vl53l0x_obj_t *tof_sensor = NULL;

    if ((tof_handle == NULL) || (tof_handle->device == NULL) || (tof_handle->type != DEVICE_VL53L0X))
    {
        system_log_printf("0,255,0\r\n");
        return;
    }

    tof_sensor = (vl53l0x_obj_t *)tof_handle->device;
    system_log_printf("%u,%u,%u\r\n",
                      tof_sensor->dis,
                      tof_sensor->status,
                      tof_sensor->updated);
}

void system_test_log_zvel(void)
{
    system_log_printf("%.2f,%.2f,%.2f,%.2f\r\n",
                      zvel_esti_read(),
                      zvel_esti_read_accel(),
                      zvel_esti_read_tof(),
                      zvel_esti_read_bias());
}

void system_test_log_flow(void)
{
    system_log_printf("flow printf in handler\r\n");
}
