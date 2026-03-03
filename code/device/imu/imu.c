#include "imu.h"
#include "device_manager.h"
#include "zf_driver_delay.h"
#include "zf_device_config.h"
#include "zf_common_debug.h"
#include <string.h>
#include <math.h>
#include <stdio.h>

// 旋转矩阵
static const float imu_rot_matrix[3][3] = {
    {0.0f, 1.0f, 0.0f},
    {1.0f, 0.0f, 0.0f},
    {0.0f, 0.0f, -1.0f}};

static void imu_rotate_data(imu_data_t *data);

// 内部辅助函数（接受 imu_obj_t*，用于内部调用）
static imu_data_t imu_get_data_internal(imu_obj_t *imu);

imu_obj_t imu_init(imu_device_enum device, spi_index_enum spi, spi_sck_pin_enum sck, spi_mosi_pin_enum mosi, spi_miso_pin_enum miso, gpio_pin_enum cs)
{
    imu_obj_t imu_obj = {0};

    imu_obj.device = device;
    imu_obj.status = 0;
    memset(&imu_obj.obj, 0, sizeof(imu_obj.obj));
    memset(imu_obj.gyro_offset, 0, sizeof(imu_obj.gyro_offset));
    memset(&imu_obj.tmp_data, 0, sizeof(imu_obj.tmp_data));

    switch (device)
    {
    case IMU_DEVICE_660RA:
    {
        imu660ra_obj_t imu = imu_imu660ra_init(
            spi, sck, mosi, miso, cs,
            IMU660RA_ACC_SAMPLE_SGN_8G,
            IMU660RA_GYRO_SAMPLE_SGN_2000DPS,
            imu660ra_config_file,
            sizeof(imu660ra_config_file));
        imu_obj.obj.imu660ra = imu;
        imu_obj.status = imu.status;
    }
    break;

    case IMU_DEVICE_660RB:
    {
        imu660rb_obj_t imu = imu_imu660rb_init(
            spi, sck, mosi, miso, cs,
            IMU660RB_ACC_SAMPLE_SGN_8G,
            IMU660RB_GYRO_SAMPLE_SGN_2000DPS);
        imu_obj.obj.imu660rb = imu;
        imu_obj.status = imu.status;
    }
    break;

    case IMU_DEVICE_963RA:
    {
        imu963ra_obj_t imu = imu_imu963ra_init(
            spi, sck, mosi, miso, cs,
            IMU963RA_ACC_SAMPLE_SGN_8G,
            IMU963RA_GYRO_SAMPLE_SGN_2000DPS,
            IMU963RA_MAG_SAMPLE_8G);
        imu_obj.obj.imu963ra = imu;
        imu_obj.status = imu.status;
    }
    break;

    case IMU_DEVICE_ICM42688:
    {
        icm42688_obj_t imu = imu_icm42688_init(
            spi, sck, mosi, miso, cs,
            ICM42688_AFS_16G,
            ICM42688_AODR_1000HZ,
            ICM42688_GFS_2000DPS,
            ICM42688_GODR_1000HZ);
        imu_obj.obj.icm42688 = imu;
        imu_obj.status = imu.status;
    }
    break;

    case IMU_DEVICE_ICM20602:
    {
        icm20602_obj_t imu = imu_icm20602_init(
            spi, sck, mosi, miso, cs,
            ICM20602_ACC_SAMPLE_SGN_8G,
            ICM20602_GYRO_SAMPLE_SGN_2000DPS);
        imu_obj.obj.icm20602 = imu;
        imu_obj.status = imu.status;
    }
    break;

    default:
        imu_obj.status = 0;
        break;
    }

    return imu_obj;
}

// 内部辅助函数（接受 imu_obj_t*）
static imu_data_t imu_get_data_internal(imu_obj_t *imu)
{
    imu_data_t data = {0};

    if (!imu || !imu->status)
    {
        // printf("IMU device not initialized.\n");
        return data;
    }

    switch (imu->device)
    {
    case IMU_DEVICE_660RA:
    {
        imu_imu660ra_get_acc(&imu->obj.imu660ra);
        imu_imu660ra_get_gyro(&imu->obj.imu660ra);

        data.accel_x = imu_imu660ra_acc_transition(&imu->obj.imu660ra, imu->obj.imu660ra.acc_x) * 9.7936f;
        data.accel_y = imu_imu660ra_acc_transition(&imu->obj.imu660ra, imu->obj.imu660ra.acc_y) * 9.7936f;
        data.accel_z = imu_imu660ra_acc_transition(&imu->obj.imu660ra, imu->obj.imu660ra.acc_z) * 9.7936f;

        data.gyro_x = imu_imu660ra_gyro_transition(&imu->obj.imu660ra, imu->obj.imu660ra.gyro_x) * 0.0174533f;
        data.gyro_y = imu_imu660ra_gyro_transition(&imu->obj.imu660ra, imu->obj.imu660ra.gyro_y) * 0.0174533f;
        data.gyro_z = imu_imu660ra_gyro_transition(&imu->obj.imu660ra, imu->obj.imu660ra.gyro_z) * 0.0174533f;
    }
    break;

    case IMU_DEVICE_660RB:
    {
        imu_imu660rb_get_acc(&imu->obj.imu660rb);
        imu_imu660rb_get_gyro(&imu->obj.imu660rb);

        data.accel_x = imu_imu660rb_acc_transition(&imu->obj.imu660rb, imu->obj.imu660rb.acc_x) * 9.7936f;
        data.accel_y = imu_imu660rb_acc_transition(&imu->obj.imu660rb, imu->obj.imu660rb.acc_y) * 9.7936f;
        data.accel_z = imu_imu660rb_acc_transition(&imu->obj.imu660rb, imu->obj.imu660rb.acc_z) * 9.7936f;

        data.gyro_x = imu_imu660rb_gyro_transition(&imu->obj.imu660rb, imu->obj.imu660rb.gyro_x) * 0.0174533f;
        data.gyro_y = imu_imu660rb_gyro_transition(&imu->obj.imu660rb, imu->obj.imu660rb.gyro_y) * 0.0174533f;
        data.gyro_z = imu_imu660rb_gyro_transition(&imu->obj.imu660rb, imu->obj.imu660rb.gyro_z) * 0.0174533f;
    }
    break;

    case IMU_DEVICE_963RA:
    {
        imu_imu963ra_get_acc(&imu->obj.imu963ra);
        imu_imu963ra_get_gyro(&imu->obj.imu963ra);

        data.accel_x = imu_imu963ra_acc_transition(&imu->obj.imu963ra, imu->obj.imu963ra.acc_x) * 9.7936f;
        data.accel_y = imu_imu963ra_acc_transition(&imu->obj.imu963ra, imu->obj.imu963ra.acc_y) * 9.7936f;
        data.accel_z = imu_imu963ra_acc_transition(&imu->obj.imu963ra, imu->obj.imu963ra.acc_z) * 9.7936f;

        data.gyro_x = imu_imu963ra_gyro_transition(&imu->obj.imu963ra, imu->obj.imu963ra.gyro_x) * 0.0174533f;
        data.gyro_y = imu_imu963ra_gyro_transition(&imu->obj.imu963ra, imu->obj.imu963ra.gyro_y) * 0.0174533f;
        data.gyro_z = imu_imu963ra_gyro_transition(&imu->obj.imu963ra, imu->obj.imu963ra.gyro_z) * 0.0174533f;
    }
    break;

    case IMU_DEVICE_ICM42688:
    {
        imu_icm42688_get_acc(&imu->obj.icm42688);
        imu_icm42688_get_gyro(&imu->obj.icm42688);

        data.accel_x = imu_icm42688_acc_transition(&imu->obj.icm42688, imu->obj.icm42688.acc_x) * 9.7936f;
        data.accel_y = imu_icm42688_acc_transition(&imu->obj.icm42688, imu->obj.icm42688.acc_y) * 9.7936f;
        data.accel_z = imu_icm42688_acc_transition(&imu->obj.icm42688, imu->obj.icm42688.acc_z) * 9.7936f;

        data.gyro_x = imu_icm42688_gyro_transition(&imu->obj.icm42688, imu->obj.icm42688.gyro_x) * 0.0174533f;
        data.gyro_y = imu_icm42688_gyro_transition(&imu->obj.icm42688, imu->obj.icm42688.gyro_y) * 0.0174533f;
        data.gyro_z = imu_icm42688_gyro_transition(&imu->obj.icm42688, imu->obj.icm42688.gyro_z) * 0.0174533f;
    }
    break;

    case IMU_DEVICE_ICM20602:
    {
        imu_icm20602_get_acc(&imu->obj.icm20602);
        imu_icm20602_get_gyro(&imu->obj.icm20602);

        data.accel_x = imu_icm20602_acc_transition(&imu->obj.icm20602, imu->obj.icm20602.acc_x) * 9.7936f;
        data.accel_y = imu_icm20602_acc_transition(&imu->obj.icm20602, imu->obj.icm20602.acc_y) * 9.7936f;
        data.accel_z = imu_icm20602_acc_transition(&imu->obj.icm20602, imu->obj.icm20602.acc_z) * 9.7936f;

        data.gyro_x = imu_icm20602_gyro_transition(&imu->obj.icm20602, imu->obj.icm20602.gyro_x) * 0.0174533f;
        data.gyro_y = imu_icm20602_gyro_transition(&imu->obj.icm20602, imu->obj.icm20602.gyro_y) * 0.0174533f;
        data.gyro_z = imu_icm20602_gyro_transition(&imu->obj.icm20602, imu->obj.icm20602.gyro_z) * 0.0174533f;
    }
    break;

    default:
        // printf("Unknown IMU device.\n");
        break;
    }

    imu_rotate_data(&data);
    imu->tmp_data = data;

    return data;
}

// 使用设备句柄的公共接口
imu_data_t imu_get_data(device_handle_t *handle)
{
    if (handle == NULL || handle->device == NULL) {
        imu_data_t data = {0};
        return data;
    }
    
    imu_obj_t *imu = (imu_obj_t *)handle->device;
    return imu_get_data_internal(imu);
}

void imu_init_offset(device_handle_t *handle)
{
    if (handle == NULL || handle->device == NULL) {
        return;
    }
    
    imu_obj_t *imu = (imu_obj_t *)handle->device;
    
    if (!imu || !imu->status)
    {
        return;
    }

    imu_data_t data;
    memset(imu->gyro_offset, 0, sizeof(imu->gyro_offset));
    
    for (int i = 0; i < 2000; i++)
    {
        data = imu_get_data_internal(imu);
        if (fabsf(data.gyro_x) + fabsf(data.gyro_y) + fabsf(data.gyro_z) >
            IMU_GYROSCOPE_THRESHOLD)
        {
            i--;
            continue;
        }
        imu->gyro_offset[0] += data.gyro_x;
        imu->gyro_offset[1] += data.gyro_y;
        imu->gyro_offset[2] += data.gyro_z;
        system_delay_ms(1);
    }
    imu->gyro_offset[0] *= 0.0005f;
    imu->gyro_offset[1] *= 0.0005f;
    imu->gyro_offset[2] *= 0.0005f;
}

void imu_remove_offset(device_handle_t *handle, imu_data_t *data)
{
    if (handle == NULL || handle->device == NULL || !data)
    {
        return;
    }
    
    imu_obj_t *imu = (imu_obj_t *)handle->device;

    data->gyro_x -= imu->gyro_offset[0];
    data->gyro_y -= imu->gyro_offset[1];
    data->gyro_z -= imu->gyro_offset[2];
}

imu_data_t imu_get_tmp_data(device_handle_t *handle)
{
    imu_data_t data = {0};
    if (handle == NULL || handle->device == NULL) {
        return data;
    }
    
    imu_obj_t *imu = (imu_obj_t *)handle->device;
    return imu->tmp_data;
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
