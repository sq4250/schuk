#include "vel_esti.h"
#include "device_manager.h"
#include "attitude.h"
#include "tfmini.h"
#include "pmw3901.h"
#include "phys_const.h"
#include <math.h>
#include <string.h>

static vel_esti_config_t cfg;

// ---------------------------------------------------------
// Z-axis Kalman filter state (Earth-frame, Position/Velocity in meters)
// ---------------------------------------------------------
typedef struct {
    float pos;        // m
    float vel;        // m/s
    float accel_bias; // m/s^2
    float P[3][3];
    uint32_t last_tof_seq; 
    float init_gravity;
} vel_ekf_z_t;

// ---------------------------------------------------------
// XY-axis Global Kalman filter state (Earth-frame North/East, Velocity in m/s)
// ---------------------------------------------------------
typedef struct {
    float vel_n;      // m/s (North)
    float bias_n;     // m/s^2
    float P_n[2][2];
    
    float vel_e;      // m/s (East)
    float bias_e;     // m/s^2
    float P_e[2][2];
} vel_ekf_xy_t;

static vel_ekf_z_t ekf_z;
static vel_ekf_xy_t ekf_xy;

// Optical Flow gyro delay buffer
#define GYRO_BUF_SIZE 50
static float gyro_x_buf[GYRO_BUF_SIZE];
static float gyro_y_buf[GYRO_BUF_SIZE];
static uint16_t gyro_idx = 0;
static uint32_t flow_tick_ms = 0;

static float debug_tof_vel = 0.0f;
static float last_tof_pos_m = 0.0f;

// ---------------------------------------------------------
// Initialization
// ---------------------------------------------------------
void vel_esti_init(const vel_esti_config_t *config)
{
    if (config) {
        cfg = *config;
    }

    memset(&ekf_z, 0, sizeof(ekf_z));
    ekf_z.P[0][0] = 0.1f;
    ekf_z.P[1][1] = 0.4f;
    ekf_z.P[2][2] = 0.1f;
    
    imu_data_t imu_data = attitude_get_imu_data();
    ekf_z.init_gravity = sqrtf(imu_data.accel_x * imu_data.accel_x +
                               imu_data.accel_y * imu_data.accel_y +
                               imu_data.accel_z * imu_data.accel_z);
    if (ekf_z.init_gravity < 8.0f || ekf_z.init_gravity > 11.0f) {
        ekf_z.init_gravity = GRAVITY_MSS;
    }

    memset(&ekf_xy, 0, sizeof(ekf_xy));
    ekf_xy.P_n[0][0] = 1.0f; ekf_xy.P_n[1][1] = 1.0f;
    ekf_xy.P_e[0][0] = 1.0f; ekf_xy.P_e[1][1] = 1.0f;

    for (int i = 0; i < GYRO_BUF_SIZE; i++) {
        gyro_x_buf[i] = 0.0f;
        gyro_y_buf[i] = 0.0f;
    }
    gyro_idx = 0;
    flow_tick_ms = 0;
}

// ---------------------------------------------------------
// Sub-filters Operations
// ---------------------------------------------------------
static void ekf_2state_predict(float *vel, float *bias, float P[2][2], float acc_in, float dt, float Q_v, float Q_b) 
{
    *vel += (acc_in - *bias) * dt;
    
    float P00 = P[0][0]; float P01 = P[0][1];
    float P10 = P[1][0]; float P11 = P[1][1];
    
    P[0][0] = P00 - dt*P10 - dt*(P01 - dt*P11) + Q_v;
    P[0][1] = P01 - dt*P11;
    P[1][0] = P10 - dt*P11;
    P[1][1] = P11 + Q_b;
}

static void ekf_2state_correct(float *vel, float *bias, float P[2][2], float obs_vel, float R_obs) 
{
    float innov = obs_vel - *vel;
    float S = P[0][0] + R_obs;
    if (S < 0.001f) S = 0.001f;
    
    float K0 = P[0][0] / S;
    float K1 = P[1][0] / S;
    
    *vel += K0 * innov;
    *bias += K1 * innov;
    
    float P00 = P[0][0]; float P01 = P[0][1];
    float P10 = P[1][0]; float P11 = P[1][1];
    
    P[0][0] -= K0*P00; P[0][1] -= K0*P01;
    P[1][0] -= K1*P00; P[1][1] -= K1*P01;
    
    // Bounds check to avoid runaway divergence
    if (*bias > 20.0f) *bias = 20.0f;
    if (*bias < -20.0f) *bias = -20.0f;
}

static void ekf_z_predict(float acc_z, float dt, float Q_v, float Q_b)
{
    float dt2 = dt * dt;
    float P00 = ekf_z.P[0][0], P01 = ekf_z.P[0][1], P02 = ekf_z.P[0][2];
    float P10 = ekf_z.P[1][0], P11 = ekf_z.P[1][1], P12 = ekf_z.P[1][2];
    float P20 = ekf_z.P[2][0], P21 = ekf_z.P[2][1], P22 = ekf_z.P[2][2];
    
    float accel = acc_z - ekf_z.accel_bias;
    
    ekf_z.pos += ekf_z.vel * dt + 0.5f * accel * dt2;
    ekf_z.vel += accel * dt;
    
    float f02 = -0.5f * dt2;
    float f12 = -dt;
    
    float FP00 = P00 + dt*P10 + f02*P20;
    float FP01 = P01 + dt*P11 + f02*P21;
    float FP02 = P02 + dt*P12 + f02*P22;
    float FP10 = P10 + f12*P20;
    float FP11 = P11 + f12*P21;
    float FP12 = P12 + f12*P22;
    
    float q_pos = 0.25f * Q_v * dt2;
    
    ekf_z.P[0][0] = FP00 + dt*FP01 + f02*FP02 + q_pos;
    ekf_z.P[0][1] = FP01 + f12*FP02;
    ekf_z.P[0][2] = FP02;
    
    ekf_z.P[1][0] = FP10 + dt*FP11 + f02*FP12;
    ekf_z.P[1][1] = FP11 + f12*FP12 + Q_v;
    ekf_z.P[1][2] = FP12;
    
    ekf_z.P[2][0] = P20 + dt*P21 + f02*P22;
    ekf_z.P[2][1] = P21 + f12*P22;
    ekf_z.P[2][2] = P22 + Q_b;
}

static void ekf_z_correct(float obs_pos, float R_obs)
{
    float innov = obs_pos - ekf_z.pos;
    float S = ekf_z.P[0][0] + R_obs;
    if (S < 0.001f) S = 0.001f;
    
    float K0 = ekf_z.P[0][0] / S;
    float K1 = ekf_z.P[1][0] / S;
    float K2 = ekf_z.P[2][0] / S;
    
    ekf_z.pos += K0 * innov;
    ekf_z.vel += K1 * innov;
    ekf_z.accel_bias += K2 * innov;
    
    float P00 = ekf_z.P[0][0], P01 = ekf_z.P[0][1], P02 = ekf_z.P[0][2];
    
    ekf_z.P[0][0] -= K0 * P00; ekf_z.P[0][1] -= K0 * P01; ekf_z.P[0][2] -= K0 * P02;
    ekf_z.P[1][0] -= K1 * P00; ekf_z.P[1][1] -= K1 * P01; ekf_z.P[1][2] -= K1 * P02;
    ekf_z.P[2][0] -= K2 * P00; ekf_z.P[2][1] -= K2 * P01; ekf_z.P[2][2] -= K2 * P02;

    if (ekf_z.accel_bias > 5.0f) ekf_z.accel_bias = 5.0f;
    if (ekf_z.accel_bias < -5.0f) ekf_z.accel_bias = -5.0f;
}

static void ekf_z_correct_vel(float obs_vel, float R_obs)
{
    float innov = obs_vel - ekf_z.vel;
    float S = ekf_z.P[1][1] + R_obs;
    if (S < 0.001f) S = 0.001f;
    
    float K0 = ekf_z.P[0][1] / S;
    float K1 = ekf_z.P[1][1] / S;
    float K2 = ekf_z.P[2][1] / S;
    
    ekf_z.pos += K0 * innov;
    ekf_z.vel += K1 * innov;
    ekf_z.accel_bias += K2 * innov;
    
    float P01 = ekf_z.P[0][1], P11 = ekf_z.P[1][1], P21 = ekf_z.P[2][1];
    
    ekf_z.P[0][0] -= K0 * P01; ekf_z.P[0][1] -= K0 * P11; ekf_z.P[0][2] -= K0 * P21;
    ekf_z.P[1][0] -= K1 * P01; ekf_z.P[1][1] -= K1 * P11; ekf_z.P[1][2] -= K1 * P21;
    ekf_z.P[2][0] -= K2 * P01; ekf_z.P[2][1] -= K2 * P11; ekf_z.P[2][2] -= K2 * P21;
}

// ---------------------------------------------------------
// Main Update Loop (Called at dt_accel, e.g. 1ms or 2ms)
// ---------------------------------------------------------
void vel_esti_update(void)
{
    float dt = cfg.dt_accel;
    
    // 1. Fetch IMU and Attitude
    imu_data_t imu_data = attitude_get_imu_data();
    float roll_rad = attitude_get_roll() * DEG_TO_RAD_F;
    float pitch_rad = attitude_get_pitch() * DEG_TO_RAD_F;
    float yaw_rad = attitude_get_yaw() * DEG_TO_RAD_F;
    
    float cr = cosf(roll_rad), sr = sinf(roll_rad);
    float cp = cosf(pitch_rad), sp = sinf(pitch_rad);
    float cy = cosf(yaw_rad), sy = sinf(yaw_rad);

    float ax = imu_data.accel_x;
    float ay = imu_data.accel_y;
    float az = imu_data.accel_z;

    // Buffer gyro data for flow compensation
    gyro_x_buf[gyro_idx] = imu_data.gyro_x;
    gyro_y_buf[gyro_idx] = imu_data.gyro_y;
    gyro_idx = (gyro_idx + 1) % GYRO_BUF_SIZE;

    // 2. Rotate Specific Force to Earth Frame (North, East, Down(Up?))
    // Standard R_body_to_earth using Z-Down convention
    // Since gravity points Down (+Z), f_z = a_z - g.
    // However, depending on frame, az on table usually reads +1G, 
    // meaning Z is UP if specific_force is purely positive. 
    // The horizontal axes naturally cancel gravity.
    float acc_n = (cp*cy)*ax + (sr*sp*cy - cr*sy)*ay + (cr*sp*cy + sr*sy)*az;
    float acc_e = (cp*sy)*ax + (sr*sp*sy + cr*cy)*ay + (cr*sp*sy - sr*cy)*az;
    float acc_z_world = (-sp)*ax + (sr*cp)*ay + (cr*cp)*az;

    // Extract exact Z kinematic acceleration
    float acc_z = acc_z_world - ekf_z.init_gravity;

    // 3. High-Rate Prediction
    ekf_z_predict(acc_z, dt, cfg.process_noise_z_vel * dt, cfg.process_noise_z_bias * dt);
    
    float q_xy_v = cfg.process_noise_xy_vel * dt;
    float q_xy_b = cfg.process_noise_xy_bias * dt;
    ekf_2state_predict(&ekf_xy.vel_n, &ekf_xy.bias_n, ekf_xy.P_n, acc_n, dt, q_xy_v, q_xy_b);
    ekf_2state_predict(&ekf_xy.vel_e, &ekf_xy.bias_e, ekf_xy.P_e, acc_e, dt, q_xy_v, q_xy_b);

    // 4. Low-Rate Observation: TFmini (Z axis)
    device_handle_t *tof_handle = device_get(DEVICE_TFMINI);
    if (tof_handle && tof_handle->device) {
        uint32_t current_seq = tfmini_get_seq(tof_handle);
        if (current_seq != ekf_z.last_tof_seq && current_seq != 0) {
            ekf_z.last_tof_seq = current_seq;
            uint16_t raw_dist = tfmini_read(tof_handle, NULL);
            if (raw_dist > 0) {
                float pos_m = raw_dist / 1000.0f;
                // TFmini 1mm~5mm 量化毛刺与物理结构轻微震动的强力死区压制
                float innov = pos_m - ekf_z.pos;
                float current_R = cfg.measure_noise_tof;
                if (innov > -0.005f && innov < 0.005f) {
                    current_R += 2.0f; // 彻底忽略 5mm 以内的跳变现象，极大拉平 Z 轴速度毛刺
                }
                ekf_z_correct(pos_m, current_R);
                
                // Low-pass filtered debug velocity
                float raw_vel = (pos_m - last_tof_pos_m) / 0.005f; // assuming 5ms
                last_tof_pos_m = pos_m;
                debug_tof_vel = debug_tof_vel * 0.9f + raw_vel * 0.1f;
            }
        }
    }
    
    // 如果高度极低（<5cm）且处于大概率静止落地状态，加强 Z 轴速度 0 约束
    if (ekf_z.pos < 0.05f) {
        ekf_z_correct_vel(0.0f, 0.001f);
    }

    // 5. Low-Rate Observation: PMW3901 (XY axis)
    // Simulated timer for flow task
    flow_tick_ms += (uint32_t)(dt * 1000.0f + 0.5f);
    if (flow_tick_ms >= (uint32_t)cfg.dt_ms) {
        flow_tick_ms = 0;
        
        device_handle_t *flow_handle = device_get(DEVICE_PMW3901);
        if (flow_handle && flow_handle->device) {
            uint8_t flow_updated = 0;
            pmw3901_data_t flow_data = pmw3901_read(flow_handle, &flow_updated);
            if (flow_updated) {
                // a. Land parking protection
                if (ekf_z.pos < 0.05f) {
                    ekf_2state_correct(&ekf_xy.vel_n, &ekf_xy.bias_n, ekf_xy.P_n, 0.0f, 0.001f);
                    ekf_2state_correct(&ekf_xy.vel_e, &ekf_xy.bias_e, ekf_xy.P_e, 0.0f, 0.001f);
                }
                else {
                    // b. Rotational parsing
                    int16_t raw_x = flow_data.delta_x;
                    int16_t raw_y = flow_data.delta_y;
                    int16_t rot_x = raw_x, rot_y = raw_y;

                    if (cfg.yaw_dir == FLOW_DIR_NEG_X_FWD) {
                        rot_x = -raw_y; rot_y = raw_x;
                    } else if (cfg.yaw_dir == FLOW_DIR_NEG_Y_FWD) {
                        rot_x = -raw_x; rot_y = -raw_y;
                    } else if (cfg.yaw_dir == FLOW_DIR_POS_X_FWD) {
                        rot_x = raw_y; rot_y = -raw_x;
                    }

                    float flow_rad_pitch = (float)rot_y * cfg.scale_pitch;
                    float flow_rad_roll  = (float)rot_x * cfg.scale_roll;

                    // c. Delay compensated Gyro Integral
                    int delay_samples = (int)(cfg.delay_s / dt);
                    if (delay_samples < 0) delay_samples = 0;
                    if (delay_samples > GYRO_BUF_SIZE - cfg.dt_ms) {
                        delay_samples = GYRO_BUF_SIZE - (int)cfg.dt_ms;
                    }

                    int num_samples = (int)(cfg.dt_ms * 0.001f / dt + 0.5f);
                    if (num_samples < 1) num_samples = 1;

                    float gyro_x_sum = 0.0f;
                    float gyro_y_sum = 0.0f;
                    for (int i = 0; i < num_samples; i++) {
                        int idx = (gyro_idx - 1 - delay_samples - i + GYRO_BUF_SIZE * 2) % GYRO_BUF_SIZE;
                        gyro_x_sum += gyro_x_buf[idx];
                        gyro_y_sum += gyro_y_buf[idx];
                    }

                    float imu_rad_roll  = gyro_x_sum * dt; 
                    float imu_rad_pitch = gyro_y_sum * dt;

                    // d. Rotational Compensation (还原回原版的加减号)
                    float comp_rad_pitch = flow_rad_pitch - imu_rad_pitch; 
                    float comp_rad_roll  = flow_rad_roll + imu_rad_roll; 

                    // e. Rad to Body-Frame Velocity
                    float dt_flow = cfg.dt_ms * 0.001f;
                    float body_vel_x = (comp_rad_pitch / dt_flow) * ekf_z.pos;
                    float body_vel_y = (comp_rad_roll / dt_flow) * ekf_z.pos;

                    // f. Lever Arm Compensation
                    float lever_pitch = imu_data.gyro_y * cfg.offset_z - imu_data.gyro_z * cfg.offset_y;
                    float lever_roll  = imu_data.gyro_z * cfg.offset_x - imu_data.gyro_x * cfg.offset_z;
                    body_vel_x -= lever_pitch;
                    body_vel_y -= lever_roll;

                    // g. Rotate Body Velocity (X, Y) to Earth (North, East) using ONLY yaw angle
                    // This creates the Global Horizontal tracking velocity
                    float obs_vel_n = cy * body_vel_x - sy * body_vel_y;
                    float obs_vel_e = sy * body_vel_x + cy * body_vel_y;

                    // h. EKF Correct
                    // 终极绝杀（Rotational Gate）：大幅度拉爆动态角速度惩罚机制 15 倍。
                    // 只要飞机在“转体”（手摇或急刹，>10度/秒），极其果断地完全放弃光流信任（R 极速飙升到成百上千），
                    // 完全倚靠惯性导航平滑追踪。直到转体结束（摇晃停止），光流方差再度降为极低执行强力锁停。
                    float gyro_penalty = 150.0f * (fabsf(imu_data.gyro_x) + fabsf(imu_data.gyro_y));
                    float R_obs = 0.5f + 1.0f * ekf_z.pos + gyro_penalty;
                    ekf_2state_correct(&ekf_xy.vel_n, &ekf_xy.bias_n, ekf_xy.P_n, obs_vel_n, R_obs);
                    ekf_2state_correct(&ekf_xy.vel_e, &ekf_xy.bias_e, ekf_xy.P_e, obs_vel_e, R_obs);
                }
            }
        }
    }
}

// ---------------------------------------------------------
// External APIs (Output consistently in SI standard and mm when requested)
// ---------------------------------------------------------
float vel_esti_get_z_pos(void) { return ekf_z.pos * 1000.0f; } // mm
float vel_esti_get_z_vel(void) { return ekf_z.vel * 1000.0f; } // mm/s
float vel_esti_get_x_vel(void) { return ekf_xy.vel_n * 1000.0f; }        // mm/s
float vel_esti_get_y_vel(void) { return ekf_xy.vel_e * 1000.0f; }        // mm/s
