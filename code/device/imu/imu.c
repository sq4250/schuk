#include "imu.h"
#include "zf_driver_delay.h"

float gyroOffset[3] = {0.0f, 0.0f, 0.0f};

static imu_device_enum curr_device;
static vuint8 imu_state = 1; // 表示初始化状态
static imu_data_t tmp_data = {0};

// 旋转矩阵
static const float imu_rot_matrix[3][3] = {
    {0.0f, 1.0f, 0.0f},
    {1.0f, 0.0f, 0.0f},
    {0.0f, 0.0f, -1.0f}};

static void imu_rotate_data(imu_data_t *data);

void imu_init(imu_device_enum device)
{
    curr_device = device;

    switch (curr_device)
    {
    case IMU_DEVICE_660RA:
        imu_state = imu660ra_init();
        break;

        // case IMU_DEVICE_660RB:
        //     imu_state = imu660rb_init();
        //     break;

    case IMU_DEVICE_963RA:
        imu_state = imu963ra_init();
        break;

        // case IMU_DEVICE_ADIS16505:
        //     imu_state = adis_init();
        //     break;

    case IMU_DEVICE_ICM42688:
        imu_state = icm42688_init();
        break;

    default:
        imu_state = 1;
        break;
    }

    if (!imu_state) // 0 表示初始化成功, 1 表示初始化失败
    {
        // handler logic
        printf("IMU SUCCESS.\n");
    }
    else
    {
        // handler logic
        printf("IMU FAILED.\n");
    }
}

imu_data_t imu_get_data(void)
{
    imu_data_t data = {0}; // 初始化为0

    if (imu_state)
    {
        printf("IMU device not initialized.\n");
        return data; // 返回默认值
    }

    switch (curr_device)
    {
    case IMU_DEVICE_660RA:
        imu660ra_get_acc();
        imu660ra_get_gyro();

        data.accel_x = imu660ra_acc_transition(imu660ra_acc_x) * 9.7936f;
        data.accel_y = imu660ra_acc_transition(imu660ra_acc_y) * 9.7936f;
        data.accel_z = imu660ra_acc_transition(imu660ra_acc_z) * 9.7936f;

        data.gyro_x = imu660ra_gyro_transition(imu660ra_gyro_x) * 0.0174533f;
        data.gyro_y = imu660ra_gyro_transition(imu660ra_gyro_y) * 0.0174533f;
        data.gyro_z = imu660ra_gyro_transition(imu660ra_gyro_z) * 0.0174533f;
        break;

        // case IMU_DEVICE_660RB:
        //     imu660rb_get_acc();
        //     imu660rb_get_gyro();

        //     data.accel_x = imu660rb_acc_transition(imu660rb_acc_x) * 9.7936f;
        //     data.accel_y = imu660rb_acc_transition(imu660rb_acc_y) * 9.7936f;
        //     data.accel_z = imu660rb_acc_transition(imu660rb_acc_z) * 9.7936f;

        //     data.gyro_x = imu660rb_gyro_transition(imu660rb_gyro_x) * 0.0174533f;
        //     data.gyro_y = imu660rb_gyro_transition(imu660rb_gyro_y) * 0.0174533f;
        //     data.gyro_z = imu660rb_gyro_transition(imu660rb_gyro_z) * 0.0174533f;
        //     break;

    case IMU_DEVICE_963RA:
        imu963ra_get_acc();
        imu963ra_get_gyro();

        data.accel_x = imu963ra_acc_transition(imu963ra_acc_x) * 9.7936f;
        data.accel_y = imu963ra_acc_transition(imu963ra_acc_y) * 9.7936f;
        data.accel_z = imu963ra_acc_transition(imu963ra_acc_z) * 9.7936f;

        data.gyro_x = imu963ra_gyro_transition(imu963ra_gyro_x) * 0.0174533f;
        data.gyro_y = imu963ra_gyro_transition(imu963ra_gyro_y) * 0.0174533f;
        data.gyro_z = imu963ra_gyro_transition(imu963ra_gyro_z) * 0.0174533f;
        break;

        // case IMU_DEVICE_ADIS16505:
        //     adis_read_data(&data);
        //     break;

    case IMU_DEVICE_ICM42688:
        icm42688_get_acc();
        icm42688_get_gyro();

        data.accel_x = icm42688_acc_transition(icm42688_acc_x) * 9.7936f;
        data.accel_y = icm42688_acc_transition(icm42688_acc_y) * 9.7936f;
        data.accel_z = icm42688_acc_transition(icm42688_acc_z) * 9.7936f;

        data.gyro_x = icm42688_gyro_transition(icm42688_gyro_x) * 0.0174533f;
        data.gyro_y = icm42688_gyro_transition(icm42688_gyro_y) * 0.0174533f;
        data.gyro_z = icm42688_gyro_transition(icm42688_gyro_z) * 0.0174533f;
        break;

    default:
        printf("Unknown IMU device.\n");
        break;
    }

    imu_rotate_data(&data);
    tmp_data = data;

    return data;
}

void imu_init_offset()
{
    imu_data_t data;
    for (int i = 0; i < 2000; i++)
    {
        data = imu_get_data();
        if (fabsf(data.gyro_x) + fabsf(data.gyro_y) + fabsf(data.gyro_z) >
            gyroscope_threshold)
        {
            i--;
            continue;
        }
        gyroOffset[0] += data.gyro_x;
        gyroOffset[1] += data.gyro_y;
        gyroOffset[2] += data.gyro_z;
        system_delay_ms(1);
    }
    gyroOffset[0] *= 0.0005f;
    gyroOffset[1] *= 0.0005f;
    gyroOffset[2] *= 0.0005f;
}

void imu_remove_offset(imu_data_t *data)
{
    data->gyro_x -= gyroOffset[0];
    data->gyro_y -= gyroOffset[1];
    data->gyro_z -= gyroOffset[2];
}

imu_data_t imu_get_tmp_data()
{
    return tmp_data;
}

static void imu_rotate_data(imu_data_t *data)
{
    imu_data_t rotated_data;

    rotated_data.accel_x = imu_rot_matrix[0][0] * data->accel_x +
                           imu_rot_matrix[0][1] * data->accel_y +
                           imu_rot_matrix[0][2] * data->accel_z;

    rotated_data.accel_y = imu_rot_matrix[1][0] * data->accel_x +
                           imu_rot_matrix[1][1] * data->accel_y +
                           imu_rot_matrix[1][2] * data->accel_z;

    rotated_data.accel_z = imu_rot_matrix[2][0] * data->accel_x +
                           imu_rot_matrix[2][1] * data->accel_y +
                           imu_rot_matrix[2][2] * data->accel_z;

    rotated_data.gyro_x = imu_rot_matrix[0][0] * data->gyro_x +
                          imu_rot_matrix[0][1] * data->gyro_y +
                          imu_rot_matrix[0][2] * data->gyro_z;

    rotated_data.gyro_y = imu_rot_matrix[1][0] * data->gyro_x +
                          imu_rot_matrix[1][1] * data->gyro_y +
                          imu_rot_matrix[1][2] * data->gyro_z;

    rotated_data.gyro_z = imu_rot_matrix[2][0] * data->gyro_x +
                          imu_rot_matrix[2][1] * data->gyro_y +
                          imu_rot_matrix[2][2] * data->gyro_z;

    *data = rotated_data;
}