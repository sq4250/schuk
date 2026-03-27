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

static flow_ekf_t ekf_pitch; // 追踪机体前后速度 (对应 Pitch)
static flow_ekf_t ekf_roll;  // 追踪机体左右速度 (对应 Roll)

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

    float Q_vel = g_flow_param.kf_q_vel * dt;     // 速度的过程噪声 (越大越听信光流)
    float Q_bias = g_flow_param.kf_q_bias * dt;   // 加速度零偏的过程噪声 (已调大，极速消除倾斜重力残差的学习与收敛)
    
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
    
    // 限制零偏范围，放宽到 2G 的误差，以防止异常发散但允许吸收极大倾角误差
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

    flow_ekf_init(&ekf_pitch);
    flow_ekf_init(&ekf_roll);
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

    // 剔除重力分量，计算纯粹的机体线性加速度
    float acc_pitch_lin = imu_data.accel_x - GRAVITY_MSS * sinf(pitch_rad);
    float acc_roll_lin = imu_data.accel_y - GRAVITY_MSS * sinf(roll_rad); 

    flow_ekf_predict(&ekf_pitch, acc_pitch_lin, 0.001f);
    flow_ekf_predict(&ekf_roll, acc_roll_lin, 0.001f);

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

        // 获取 TOF 激光测距高度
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
            // 如果飞机贴地或高度不可靠，注入高置信度的 0 速度观测
            // 强行把速度刹车归零，并瞬间让零偏估计吸收掉机体倾斜带来的重力残差
            flow_ekf_correct(&ekf_pitch, 0.0f, 0.001f);
            flow_ekf_correct(&ekf_roll, 0.0f, 0.001f);
        }
        else 
        {
            // b. 将光流像素位移映射到 Pitch/Roll 物理轴
            // 提供支持 0, 90, 180, 270 度的软件一键旋转换算支持
            int16 raw_x = flow_data.delta_x;
            int16 raw_y = flow_data.delta_y;
            int16 rot_x = raw_x;
            int16 rot_y = raw_y;

            if (g_flow_param.yaw_dir == FLOW_DIR_NEG_X_FWD) {
                rot_x = -raw_y;
                rot_y = raw_x;
            } else if (g_flow_param.yaw_dir == FLOW_DIR_NEG_Y_FWD) {
                rot_x = -raw_x;
                rot_y = -raw_y;
            } else if (g_flow_param.yaw_dir == FLOW_DIR_POS_X_FWD) {
                rot_x = raw_y;
                rot_y = -raw_x;
            }
            
            // 基于目前为您校准的绝密基准态(0度)：旋转后的 Y 对应 Pitch，X 对应 Roll
            float flow_rad_pitch = (float)rot_y * g_flow_param.scale_pitch;
            float flow_rad_roll  = (float)rot_x * g_flow_param.scale_roll;
            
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

            // d. 旋转补偿 (从光流中剔除由纯角度旋转带来的假位移)
            float comp_rad_pitch = flow_rad_pitch - imu_rad_pitch; 
            float comp_rad_roll  = flow_rad_roll + imu_rad_roll; 

            // e. 将补偿后的纯物理弧度转化为实际平移线速度 (m/s)
            float dt_flow = g_flow_param.dt_ms * 0.001f;
            float vel_obs_pitch = (comp_rad_pitch / dt_flow) * height_m;
            float vel_obs_roll  = (comp_rad_roll / dt_flow) * height_m;

            // f. 杠杆臂补偿 (剔除偏心安装时旋转带来的物理甩位真速度)
            float lever_pitch = imu_data.gyro_y * g_flow_param.offset_z - imu_data.gyro_z * g_flow_param.offset_y;
            float lever_roll  = imu_data.gyro_z * g_flow_param.offset_x - imu_data.gyro_x * g_flow_param.offset_z;

            // 根据实机物理右手定则推断的负号，如需反转可更改为正号
            vel_obs_pitch -= lever_pitch;
            vel_obs_roll  -= lever_roll;

            // g. EKF 动态方差注入更新
            float R_obs = 1.0f + 2.0f * height_m;  // 随高度增加，光流的散粒噪声通常变大
            flow_ekf_correct(&ekf_pitch, vel_obs_pitch, R_obs);
            flow_ekf_correct(&ekf_roll, vel_obs_roll, R_obs);
        }

        // 最终输出：Roll 对应左右平移，Pitch 对应前后平移
        printf("%.5f,%.5f\r\n", ekf_roll.vel, ekf_pitch.vel);
    }
}

// -----------------------------------------------------------------------------
// 外部数据获取接口
// -----------------------------------------------------------------------------
float flow_get_vel_pitch(void)
{
    return ekf_pitch.vel;
}

float flow_get_vel_roll(void)
{
    return ekf_roll.vel;
}
