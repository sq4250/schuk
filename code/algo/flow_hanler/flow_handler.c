#include "flow_handler.h"
#include "device_manager.h"
#include "pmw3901.h"
#include "attitude.h"
#include "imu.h"
#include "filter.h"
#include <math.h>
#include "phys_const.h"
#include "vl53l0x.h"

// =========================================================================
// 参数配置
// =========================================================================
static float k_flow = 0.0021f;          // 光流换算比例（根据您的日志精确计算得出！）
static const float flow_delay = 0.015f;        // 延迟时间 (s)
static const uint32 flow_dt_ms = 20;           // 光流周期 (ms)

#define GYRO_BUF_SIZE 50
static float gyro_x_buf[GYRO_BUF_SIZE] = {0};
static float gyro_y_buf[GYRO_BUF_SIZE] = {0};
static uint16 gyro_idx = 0;
static uint32 flow_timer = 0;

// =========================================================================
// 卡尔曼滤波器结构 (每个轴)
// 状态量 X = [纯水平速度 (v), 横向加速度零偏 (bias)]
// =========================================================================
typedef struct {
    float vel;
    float bias;
    float P[2][2];
} flow_kf_t;

static flow_kf_t kf_x;
static flow_kf_t kf_y;

static void flow_kf_init(flow_kf_t *kf) {
    kf->vel = 0.0f;
    kf->bias = 0.0f;
    kf->P[0][0] = 1.0f; kf->P[0][1] = 0.0f;
    kf->P[1][0] = 0.0f; kf->P[1][1] = 1.0f;
}

// KF 预测步（1000Hz 运行）
static void flow_kf_predict(flow_kf_t *kf, float a_lin, float dt) {
    // 状态预测: v = v + (a - bias) * dt
    kf->vel += (a_lin - kf->bias) * dt;
    
    // 协方差预测
    float Q_v = 2.0f * dt;     // 速度过程噪声 (兼顾平移跟手与抗旋转扰动的均衡点)
    float Q_b = 0.001f * dt;   // 零偏过程噪声
    
    float P00 = kf->P[0][0];
    float P01 = kf->P[0][1];
    float P10 = kf->P[1][0];
    float P11 = kf->P[1][1];
    
    kf->P[0][0] = P00 - dt * P10 - dt * (P01 - dt * P11) + Q_v;
    kf->P[0][1] = P01 - dt * P11;
    kf->P[1][0] = P10 - dt * P11;
    kf->P[1][1] = P11 + Q_b;
}

// KF 修正步（当有新的光流数据时运行）
static void flow_kf_correct(flow_kf_t *kf, float z_vel, float R_v) {
    // 创新值 (观测误差)
    float y = z_vel - kf->vel;
    
    // 创新协方差
    float S = kf->P[0][0] + R_v;
    if (S < 0.001f) S = 0.001f;
    
    // 卡尔曼增益
    float K0 = kf->P[0][0] / S;
    float K1 = kf->P[1][0] / S;
    
    // 状态更新
    kf->vel += K0 * y;
    kf->bias += K1 * y;
    
    // 协方差更新
    float P00 = kf->P[0][0];
    float P01 = kf->P[0][1];
    float P10 = kf->P[1][0];
    float P11 = kf->P[1][1];
    
    kf->P[0][0] = P00 - K0 * P00;
    kf->P[0][1] = P01 - K0 * P01;
    kf->P[1][0] = P10 - K1 * P00;
    kf->P[1][1] = P11 - K1 * P01;
    
    // 限制零偏，防止飞车
    if (kf->bias > 2.0f) kf->bias = 2.0f;
    if (kf->bias < -2.0f) kf->bias = -2.0f;
}

void flow_handler_init(void)
{
    for (int i = 0; i < GYRO_BUF_SIZE; i++) {
        gyro_x_buf[i] = 0.0f;
        gyro_y_buf[i] = 0.0f;
    }
    gyro_idx = 0;
    flow_timer = 0;

    flow_kf_init(&kf_x);
    flow_kf_init(&kf_y);
}

void flow_handler_callback(void)
{
    // ===================================
    // 1. 高频 (1000Hz) 数据采集与 KF 预测
    // ===================================
    imu_data_t imu_data = attitude_get_imu_data();
    
    // 压入光流所需的陀螺仪缓冲
    gyro_x_buf[gyro_idx] = imu_data.gyro_x;
    gyro_y_buf[gyro_idx] = imu_data.gyro_y;
    gyro_idx = (gyro_idx + 1) % GYRO_BUF_SIZE;

    // 获取姿态角以消除重力影响
    float pitch_rad = attitude_get_pitch() * DEG_TO_RAD_F;
    float roll_rad = attitude_get_roll() * DEG_TO_RAD_F;

    // 获取机体坐标系下的 "水平原生加速度" (扣除重力分量)
    // 设飞机朝前为 X 正向，偏右为 Y 正向。
    // 如果仰头 (Pitch>0)，重力向后，X轴量到正重力分量，故需减去。
    float ax_lin = imu_data.accel_x - GRAVITY_MSS * sinf(pitch_rad);
    // 如果右滚 (Roll>0)，重力向右，Y轴量到正重力分量，故需减去。
    float ay_lin = imu_data.accel_y - GRAVITY_MSS * sinf(roll_rad); 

    // 对两个维度的加速度分别做 1ms 预测积分
    flow_kf_predict(&kf_x, ax_lin, 0.001f);
    flow_kf_predict(&kf_y, ay_lin, 0.001f);

    // ===================================
    // 2. 低频 (20ms) 光流观测更新
    // ===================================
    flow_timer++;
    if (flow_timer >= flow_dt_ms)
    {
        flow_timer = 0;

        device_handle_t *flow_handle = device_get(DEVICE_PMW3901);
        if (!flow_handle || !flow_handle->device || flow_handle->type != DEVICE_PMW3901)
            return;

        uint8 flow_updated = 0;
        pmw3901_data_t flow_data = pmw3901_read(flow_handle, &flow_updated);
        if (!flow_updated)
            return;

        // a. 读取光流偏角
        float flow_rad_x = (float)flow_data.delta_x * k_flow;
        float flow_rad_y = (float)flow_data.delta_y * k_flow;
        
        // b. 读取对齐后的陀螺仪累计
        int delay_samples = (int)(flow_delay / 0.001f);
        if (delay_samples < 0) delay_samples = 0;
        if (delay_samples > GYRO_BUF_SIZE - flow_dt_ms) delay_samples = GYRO_BUF_SIZE - flow_dt_ms;

        float gyro_x_sum = 0.0f, gyro_y_sum = 0.0f;
        for (int i = 0; i < flow_dt_ms; i++) {
            int idx = (gyro_idx - 1 - delay_samples - i + GYRO_BUF_SIZE * 2) % GYRO_BUF_SIZE;
            gyro_x_sum += gyro_x_buf[idx];
            gyro_y_sum += gyro_y_buf[idx];
        }
        // 【核心修正】：经过确认，您的 IMU 底层驱动代码（imu660ra.c 第三百行附近）已经强制乘了 DEG_TO_RAD_F。
        // 所以 gyro 本身已经是弧度/秒 (rad/s)！千万不能再乘 PI/180 了，否则会缩小 57倍！
        float imu_rad_x = gyro_x_sum * 0.001f; 
        float imu_rad_y = gyro_y_sum * 0.001f;      // c. 获取纯粹由平移产生的光流物理弧度
        float comp_rad_x = flow_rad_x - imu_rad_x; 
        float comp_rad_y = flow_rad_y - imu_rad_y; 

        // d. 获取高度
        static float height_m = 0.0f;
        device_handle_t *tof_handle = device_get(DEVICE_VL53L0X);
        if (tof_handle && tof_handle->device && tof_handle->type == DEVICE_VL53L0X) {
            uint8 tof_updated = 0;
            uint16 tof_dist = vl53l0x_read(tof_handle, &tof_updated);
            if (tof_dist > 0) height_m = (float)tof_dist / 1000.0f;
        }

        // e. KF 观测修正 (仅当高度在合理范围时)
        if (height_m > 0.1f)
        {
            float dt_flow = flow_dt_ms * 0.001f;
            
            // 观测到的原始光流线速度
            float vel_x_obs = (comp_rad_x / dt_flow) * height_m;
            float vel_y_obs = (comp_rad_y / dt_flow) * height_m;

            // R_v: 观测噪声。恢复基础值为 1.0f，上天后能再次平滑滤除旋转时漏掉的那点点假残差。
            float R_v = 1.0f + 2.0f * height_m;

            flow_kf_correct(&kf_x, vel_x_obs, R_v);
            flow_kf_correct(&kf_y, vel_y_obs, R_v);
        }

        // ===================================
        // 3. 打印最终融合完成的结果
        // ===================================
        // kf_y.vel 就是非常丝滑且抗扰动的水平速度！
        printf("%.5f,%.5f,%.5f\r\n", flow_rad_y, imu_rad_y, kf_y.vel);
    }
}
