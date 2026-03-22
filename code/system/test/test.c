#include "test.h"

#include "attitude.h"
#include "algo/zvel_esti/zvel_esti.h"
#include "device_manager.h"
#include "system/log/system_log.h"
#include "vl53l0x.h"
#include "pmw3901.h"

static system_test_mode_t s_system_test_mode = SYSTEM_TEST_MODE_OFF;

void system_test_set_mode(system_test_mode_t mode)
{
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
    device_handle_t *flow_handle = device_get(DEVICE_PMW3901);
    device_handle_t *tof_handle = device_get(DEVICE_VL53L0X);
    pmw3901_data_t flow_data = {0};
    vl53l0x_obj_t *tof_sensor = NULL;
    imu_data_t imu_data;
    int16 compensated_delta_x, compensated_delta_y;

    if ((flow_handle == NULL) || (flow_handle->device == NULL) || (flow_handle->type != DEVICE_PMW3901) ||
        (tof_handle == NULL) || (tof_handle->device == NULL) || (tof_handle->type != DEVICE_VL53L0X))
    {
        system_log_printf("0,0,0,0,0,0\r\n");
        return;
    }

    tof_sensor = (vl53l0x_obj_t *)tof_handle->device;
    flow_data = pmw3901_read(flow_handle, NULL);
    imu_data = attitude_get_imu_data();

    // 旋转补偿：使用 gyro_z (yaw 轴角速度) 补偿光流测量值
    // 假设采样周期约 0.01s，gyro_z 单位为 °/s
    compensated_delta_x = flow_data.delta_x + (int16)(imu_data.gyro_z * 0.01f * tof_sensor->dis / 10.0f);
    compensated_delta_y = flow_data.delta_y - (int16)(imu_data.gyro_x * 0.01f * tof_sensor->dis / 10.0f);

    system_log_printf("%u,%d,%d,%u\r\n",
                      tof_sensor->dis,
                      compensated_delta_x * tof_sensor->dis,
                      compensated_delta_y * tof_sensor->dis,
                      flow_data.squal);
}
