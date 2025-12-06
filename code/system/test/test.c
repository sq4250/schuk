#include "test.h"
#include "init.h"
#include "stp23l.h"
#include "imu.h"
#include "attitude.h"

void test_system()
{
    // motor test
    motor_set_pwm(&pf, 510);
    motor_set_pwm(&rf, 510);
    motor_set_pwm(&pb, 510);
    motor_set_pwm(&rb, 510);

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
    //     imu_data = imu_get_tmp_data();
    //     printf("%.2f, %.2f, %.2f, %.2f, %.2f, %.2f\r\n",
    //            imu_data.accel_x, imu_data.accel_y, imu_data.accel_z,
    //            imu_data.gyro_x, imu_data.gyro_y, imu_data.gyro_z);
    // }

    // attitude test
    // while (1)
    // {
    //     printf("roll: %.2f pitch: %.2f yaw: %.2f\r\n",
    //            attitude_get_roll(), attitude_get_pitch(), attitude_get_yaw());

    //     system_delay_ms(100);
    // }

    // pid params test
    
}