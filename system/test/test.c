#include "test.h"
#include "init.h"
#include "stp23l.h"
#include "imu.h"
#include "attitude.h"
#include "zf_driver_delay.h"
#include "device_manager.h"

void test_system()
{
    // motor test
    motor_set_duty(&lf, 530);
    motor_set_duty(&rf, 530);
    motor_set_duty(&lb, 0);
    motor_set_duty(&rb, 0);

    // stp23l test
    // stp23l_frame_t frame;
    // while (1)
    // {
    //     stp23l_pop_frame(&stp23l, &frame);
    //     printf("%d\r\n", frame.points[0].distance);
    //     system_delay_ms(100);
    // }

    // imu test
    // imu_data_t imu_data;
    // while (1)
    // {
    //     system_delay_ms(100);
    //     // printf("imu test\r\n");
    //     device_handle_t *imu_dev = device_get(DEVICE_IMU);
    //     if (imu_dev) {
    //         imu_data = attitude_get_imu_data();
    //         printf("%.2f, %.2f, %.2f, %.2f, %.2f, %.2f\r\n",
    //            imu_data.accel_x, imu_data.accel_y, imu_data.accel_z,
    //            imu_data.gyro_x, imu_data.gyro_y, imu_data.gyro_z);
    // }

    // attitude test
    while (1)
    {
        printf("roll: %.2f pitch: %.2f yaw: %.2f\r\n",
               attitude_get_roll(), attitude_get_pitch(), attitude_get_yaw());

        system_delay_ms(100);
    }

    // pid params test
}