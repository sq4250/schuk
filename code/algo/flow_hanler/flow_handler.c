#include "flow_handler.h"
#include "device_manager.h"
#include "pmw3901.h"
#include "attitude.h"
#include "imu.h"
#include "filter.h"
#include <math.h>
#include "phys_const.h"
#include "vl53l0x.h"

// -----------------------------------------------------------------------------
// 参数配置全局存储
// -----------------------------------------------------------------------------
static flow_param_t g_flow_param;

// -----------------------------------------------------------------------------
// 状态变量与环形缓冲区
// -----------------------------------------------------------------------------
#define GYRO_BUF_SIZE 50
static float gyro_x_buf[GYRO_BUF_SIZE] = {0};
static float gyro_y_buf[GYRO_BUF_SIZE] = {0};

static uint16 gyro_idx = 0;
static uint32 flow_timer = 0;

// -----------------------------------------------------------------------------
// 二态卡尔曼滤波器 (估计水平速度与加速度计零偏)
// -----------------------------------------------------------------------------
typedef struct {
    float vel;
    float bias;
    float P[2][2];
} flow_ekf_t;

static flow_ekf_t ekf_x; // 追踪机体 X 轴 (前后) 速度
static flow_ekf_t ekf_y; // 追踪机体 Y 轴 (左右) 速度

static void flow_ekf_init(flow_ekf_t *kf) 
{
    kf->vel = 0.0f;
    kf->bias = 0.0f;
    kf->P[0][0] = 1.0f; kf->P[0][1] = 0.0f;
    kf->P[1][0] = 0.0f; kf->P[1][1] = 1.0f;
}

static void flow_ekf_predict(flow_ekf_t *kf, float acc_lin, float dt) 
{
    kf->vel += (acc_lin - kf->bias) * dt;

    float Q_vel = g_flow_param.kf_q_vel * dt;     // 速度的过程噪声
    float Q_bias = g_flow_param.kf_q_bias * dt;   // 加速度零偏的过程噪声
    
    float P00 = kf->P[0][0];
    float P01 = kf->P[0][1];
    float P10 = kf->P[1][0];
    float P11 = kf->P[1][1];
    
    kf->P[0][0] = P00 - dt * P10 - dt * (P01 - dt * P11) + Q_vel;
    kf->P[0][1] = P01 - dt * P11;
    kf->P[1][0] = P10 - dt * P11;
    kf->P[1][1] = P11 + Q_bias;
}

static void flow_ekf_correct(flow_ekf_t *kf, float vel_obs, float R_obs) 
{
    float innov = vel_obs - kf->vel;
    float S = kf->P[0][0] + R_obs;
    
    if (S < 0.001f) {
        S = 0.001f;
    }
    
    float K0 = kf->P[0][0] / S;
    float K1 = kf->P[1][0] / S;
    
    kf->vel += K0 * innov;
    kf->bias += K1 * innov;
    
    float P00 = kf->P[0][0];
    float P01 = kf->P[0][1];
    float P10 = kf->P[1][0];
    float P11 = kf->P[1][1];
    
    kf->P[0][0] = P00 - K0 * P00;
    kf->P[0][1] = P01 - K0 * P01;
    kf->P[1][0] = P10 - K1 * P00;
    kf->P[1][1] = P11 - K1 * P01;
    
    if (kf->bias > 20.0f) kf->bias = 20.0f;
    if (kf->bias < -20.0f) kf->bias = -20.0f;
}

// -----------------------------------------------------------------------------
// 核心逻辑与调用接口
// -----------------------------------------------------------------------------
void flow_handler_init(const flow_param_t *param)
{
    if (param) {
        g_flow_param = *param;
    }

    for (int i = 0; i < GYRO_BUF_SIZE; i++) {
        gyro_x_buf[i] = 0.0f;
        gyro_y_buf[i] = 0.0f;
    }
    gyro_idx = 0;
    flow_timer = 0;

    flow_ekf_init(&ekf_x);
    flow_ekf_init(&ekf_y);
}

void flow_handler_callback(void)
{
    imu_data_t imu_data = attitude_get_imu_data();
    
    // 1. 维护高频循环缓冲区，用于光流数据的延迟对齐
    gyro_x_buf[gyro_idx] = imu_data.gyro_x;
    gyro_y_buf[gyro_idx] = imu_data.gyro_y;
    gyro_idx = (gyro_idx + 1) % GYRO_BUF_SIZE;

    // 2. 高频预测步 (积分线性加速度)
    float pitch_rad = attitude_get_pitch() * DEG_TO_RAD_F;
    float roll_rad = attitude_get_roll() * DEG_TO_RAD_F;

    float acc_x_lin = imu_data.accel_x - GRAVITY_MSS * sinf(pitch_rad);
    float acc_y_lin = imu_data.accel_y - GRAVITY_MSS * sinf(roll_rad); 

    flow_ekf_predict(&ekf_x, acc_x_lin, 0.001f);
    flow_ekf_predict(&ekf_y, acc_y_lin, 0.001f);

    // 3. 低频观测步 (处理光流观测数据)
    flow_timer++;
    if (flow_timer >= g_flow_param.dt_ms)
    {
        flow_timer = 0;

        device_handle_t *flow_handle = device_get(DEVICE_PMW3901);
        if (!flow_handle || !flow_handle->device || flow_handle->type != DEVICE_PMW3901) {
            return;
        }

        uint8 flow_updated = 0;
        pmw3901_data_t flow_data = pmw3901_read(flow_handle, &flow_updated);
        if (!flow_updated) {
            return;
        }

        static float height_m = 0.0f;
        device_handle_t *tof_handle = device_get(DEVICE_VL53L0X);
        if (tof_handle && tof_handle->device && tof_handle->type == DEVICE_VL53L0X) {
            uint8 tof_updated = 0;
            uint16 tof_dist = vl53l0x_read(tof_handle, &tof_updated);
            if (tof_dist > 0) height_m = (float)tof_dist / 1000.0f;
        }

        // a. 贴地停泊保护逻辑
        if (height_m < 0.05f) 
        {
            flow_ekf_correct(&ekf_x, 0.0f, 0.001f);
            flow_ekf_correct(&ekf_y, 0.0f, 0.001f);
        }
        else 
        {
            // b. 将光流像素位移映射到机体物理轴
            float flow_rad_x = (float)flow_data.delta_y * g_flow_param.scale_x_fwd;
            float flow_rad_y = (float)flow_data.delta_x * g_flow_param.scale_y_side;
            
            // c. 计算严格时间对齐的陀螺仪历史数据积分
            int delay_samples = (int)(g_flow_param.delay_s / 0.001f);
            if (delay_samples < 0) delay_samples = 0;
            if (delay_samples > GYRO_BUF_SIZE - g_flow_param.dt_ms) {
                delay_samples = GYRO_BUF_SIZE - g_flow_param.dt_ms;
            }

            float gyro_x_sum = 0.0f; 
            float gyro_y_sum = 0.0f;
            for (uint32 i = 0; i < g_flow_param.dt_ms; i++) {
                int idx = (gyro_idx - 1 - delay_samples - i + GYRO_BUF_SIZE * 2) % GYRO_BUF_SIZE;
                gyro_x_sum += gyro_x_buf[idx];
                gyro_y_sum += gyro_y_buf[idx];
            }

            float imu_rad_roll  = gyro_x_sum * 0.001f; 
            float imu_rad_pitch = gyro_y_sum * 0.001f;

            // d. 旋转补偿 
            float comp_rad_x = flow_rad_x - imu_rad_pitch; 
            float comp_rad_y = flow_rad_y + imu_rad_roll; 

            // e. 转化为线速度
            float dt_flow = g_flow_param.dt_ms * 0.001f;
            float vel_obs_x = (comp_rad_x / dt_flow) * height_m;
            float vel_obs_y = (comp_rad_y / dt_flow) * height_m;

            // f. 杠杆臂补偿
            float lever_fwd = imu_data.gyro_y * g_flow_param.offset_z - imu_data.gyro_z * g_flow_param.offset_y;
            float lever_side = imu_data.gyro_z * g_flow_param.offset_x - imu_data.gyro_x * g_flow_param.offset_z;

            vel_obs_x -= lever_fwd;
            vel_obs_y -= lever_side;

            // g. EKF 动态方差注入更新
            float R_obs = 1.0f + 2.0f * height_m;
            flow_ekf_correct(&ekf_x, vel_obs_x, R_obs);
            flow_ekf_correct(&ekf_y, vel_obs_y, R_obs);
        }

        // 最终输出：X轴 (前后机头方向), Y轴 (左右机翼方向)
        printf("%.5f,%.5f\r\n", ekf_x.vel, ekf_y.vel);
    }
}
