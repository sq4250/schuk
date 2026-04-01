#include "rotate_comp.h"
#include "attitude.h"

rotate_comp_t comp;

void rotate_comp_init(float k_x, float k_y, uint16 delay_samples)
{
    comp.comp_flow_x = 0.0f;
    comp.comp_flow_y = 0.0f;
    comp.k_x = k_x;
    comp.k_y = k_y;
    comp.buf_head = 0;
    comp.delay_samples = delay_samples;

    // 初始化陀螺仪缓冲区
    for (uint16 i = 0; i < ROTATE_COMP_GYRO_BUF_SIZE; i++)
    {
        comp.gyro_x_buf[i] = 0.0f;
        comp.gyro_y_buf[i] = 0.0f;
    }

    // 初始化巴特沃斯滤波器 (采样频率1000Hz, 截止频率20Hz)
    filter_lp1_init(&comp.filter_x, 0.5f);
}

float rotate_comp_x(float flow_x, uint16 delay) {
    float gyro_x = attitude_get_imu_data().gyro_x;
    // 使用延迟对应的陀螺仪数据进行补偿
    float comp_flow_x = flow_x - gyro_x * comp.k_x;

    printf("%f,%f,%f\n", gyro_x, flow_x, comp_flow_x);
    return comp_flow_x;
}

float rotate_comp_y(float flow_y) {
    float comp_flow_y = flow_y - attitude_get_imu_data().gyro_y * comp.k_y;
    printf("%f,%f,%f\n", attitude_get_imu_data().gyro_y, flow_y, comp_flow_y);

    return comp_flow_y;
}