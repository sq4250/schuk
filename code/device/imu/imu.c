#include "imu.h"
#include "device_manager.h"
#include "zf_driver_delay.h"
#include "zf_device_config.h"
#include "zf_common_debug.h"
#include <string.h>
#include <math.h>
#include <stdio.h>

// ============================================================================
// Core IMU Logic
// ============================================================================

static void imu_rotate_data(imu_obj_t *imu, imu_data_t *data);
static imu_data_t imu_get_data_internal(imu_obj_t *imu);

imu_obj_t imu_init(const imu_ops_t *ops, spi_index_enum spi, spi_sck_pin_enum sck, spi_mosi_pin_enum mosi, spi_miso_pin_enum miso, gpio_pin_enum cs)
{
    imu_obj_t imu_obj = {0};

    memset(imu_obj.obj_data, 0, sizeof(imu_obj.obj_data));
    memset(imu_obj.gyro_offset, 0, sizeof(imu_obj.gyro_offset));

    // 初始化一个默认的旋转矩阵 (单位阵)
    memset(imu_obj.rot_matrix, 0, sizeof(imu_obj.rot_matrix));
    imu_obj.rot_matrix[0][0] = 1.0f;
    imu_obj.rot_matrix[1][1] = 1.0f;
    imu_obj.rot_matrix[2][2] = 1.0f;

    imu_obj.ops = ops;

    // 调用多态初始化
    if (imu_obj.ops && imu_obj.ops->init)
    {
        imu_obj.ops->init(imu_obj.obj_data, spi, sck, mosi, miso, cs);
        imu_obj.status = imu_obj.ops->get_status(imu_obj.obj_data);
    }
    else
    {
        imu_obj.status = 0;
    }

    // 这里您可以插入向后兼容的代码，如果不调用 imu_set_orientation 则使用单位阵

    return imu_obj;
}

// 设置方向映射
void imu_set_orientation(device_handle_t *handle, imu_axis_enum forward_axis, imu_axis_enum up_axis)
{
    if (handle == NULL || handle->device == NULL) return;
    imu_obj_t *imu = (imu_obj_t *)handle->device;
    
    // 清空矩阵
    memset(imu->rot_matrix, 0, sizeof(imu->rot_matrix));
    
    // 映射 X 行 (Forward)
    int fwd_idx = forward_axis / 2; // 0:X, 1:Y, 2:Z
    float fwd_sign = (forward_axis % 2 == 0) ? 1.0f : -1.0f;
    imu->rot_matrix[0][fwd_idx] = fwd_sign;
    
    // 映射 Z 行 (Up)
    int up_idx = up_axis / 2;
    float up_sign = (up_axis % 2 == 0) ? 1.0f : -1.0f;
    imu->rot_matrix[2][up_idx] = up_sign;
    
    // 根据右手定则叉乘计算 Y 行 (Left = Up x Forward  => Y = Z x X)
    imu->rot_matrix[1][0] = imu->rot_matrix[2][1] * imu->rot_matrix[0][2] - imu->rot_matrix[2][2] * imu->rot_matrix[0][1];
    imu->rot_matrix[1][1] = imu->rot_matrix[2][2] * imu->rot_matrix[0][0] - imu->rot_matrix[2][0] * imu->rot_matrix[0][2];
    imu->rot_matrix[1][2] = imu->rot_matrix[2][0] * imu->rot_matrix[0][1] - imu->rot_matrix[2][1] * imu->rot_matrix[0][0];
}

// 内部获取数据辅助函数
static imu_data_t imu_get_data_internal(imu_obj_t *imu)
{
    imu_data_t data = {0};

    if (!imu || !imu->status || !imu->ops || !imu->ops->get_acc_gyro)
    {
        return data;
    }

    float acc[3] = {0}, gyro[3] = {0};
    
    // 多态调用获取原始未旋转的物理单位数据
    imu->ops->get_acc_gyro(imu->obj_data, acc, gyro);

    data.accel_x = acc[0];
    data.accel_y = acc[1];
    data.accel_z = acc[2];
    data.gyro_x = gyro[0];
    data.gyro_y = gyro[1];
    data.gyro_z = gyro[2];

    // 应用配置的旋转映射矩阵
    imu_rotate_data(imu, &data);

    return data;
}

// 矩阵变换
static void imu_rotate_data(imu_obj_t *imu, imu_data_t *data)
{
    float acc_out[3], gyro_out[3];
    float acc_in[3] = {data->accel_x, data->accel_y, data->accel_z};
    float gyro_in[3] = {data->gyro_x, data->gyro_y, data->gyro_z};

    for(int i = 0; i < 3; i++) {
        acc_out[i] = imu->rot_matrix[i][0] * acc_in[0] +
                     imu->rot_matrix[i][1] * acc_in[1] +
                     imu->rot_matrix[i][2] * acc_in[2];
                     
        gyro_out[i] = imu->rot_matrix[i][0] * gyro_in[0] +
                      imu->rot_matrix[i][1] * gyro_in[1] +
                      imu->rot_matrix[i][2] * gyro_in[2];
    }

    data->accel_x = acc_out[0];
    data->accel_y = acc_out[1];
    data->accel_z = acc_out[2];
    data->gyro_x = gyro_out[0];
    data->gyro_y = gyro_out[1];
    data->gyro_z = gyro_out[2];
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
    // 均值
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
