#include "z_velocity_filter.h"
#include "device_manager.h"
#include "attitude.h"
#include "vl53l0x.h"
#include "rte.h"

#include <math.h>

#define DEG_TO_RAD_F (0.01745329252f)
#define TOF_VEL_MEASURE_NOISE_SCALE_F (45.0f)
#define TOF_VEL_MEASURE_NOISE_MIN_F   (240.0f)

static z_velocity_filter_t filter;
static bool multicore_mode = false;
static rte_z_velocity_t remote_z_velocity = {0};
static bool remote_z_velocity_valid = false;

static bool z_velocity_refresh_remote_cache(void)
{
    rte_z_velocity_t zvel;

    if (!multicore_mode)
    {
        return false;
    }

    if (rte_read_z_velocity(&zvel))
    {
        remote_z_velocity = zvel;
        remote_z_velocity_valid = true;
    }

    return remote_z_velocity_valid;
}

static void z_velocity_filter_symmetrize_covariance(void)
{
    filter.P[1][0] = 0.5f * (filter.P[1][0] + filter.P[0][1]);
    filter.P[0][1] = filter.P[1][0];

    filter.P[2][0] = 0.5f * (filter.P[2][0] + filter.P[0][2]);
    filter.P[0][2] = filter.P[2][0];

    filter.P[2][1] = 0.5f * (filter.P[2][1] + filter.P[1][2]);
    filter.P[1][2] = filter.P[2][1];

    if (filter.P[0][0] < 0.01f)
    {
        filter.P[0][0] = 0.01f;
    }
    if (filter.P[1][1] < 0.01f)
    {
        filter.P[1][1] = 0.01f;
    }
    if (filter.P[2][2] < 0.001f)
    {
        filter.P[2][2] = 0.001f;
    }
}

static void z_velocity_filter_correct_with_tof_velocity(float measured_velocity)
{
    float measure_noise_velocity;
    float innovation;
    float S;
    float K0;
    float K1;
    float K2;
    float P00;
    float P01;
    float P02;
    float P10;
    float P11;
    float P12;
    float P20;
    float P21;
    float P22;

    measure_noise_velocity = filter.measure_noise_tof * TOF_VEL_MEASURE_NOISE_SCALE_F;
    if (measure_noise_velocity < TOF_VEL_MEASURE_NOISE_MIN_F)
    {
        measure_noise_velocity = TOF_VEL_MEASURE_NOISE_MIN_F;
    }

    P00 = filter.P[0][0];
    P01 = filter.P[0][1];
    P02 = filter.P[0][2];
    P10 = filter.P[1][0];
    P11 = filter.P[1][1];
    P12 = filter.P[1][2];
    P20 = filter.P[2][0];
    P21 = filter.P[2][1];
    P22 = filter.P[2][2];

    innovation = measured_velocity - filter.velocity;
    S = P11 + measure_noise_velocity;
    if (S < 1.0f)
    {
        S = 1.0f;
    }

    K0 = P01 / S;
    K1 = P11 / S;
    K2 = P21 / S;

    filter.position = filter.position + K0 * innovation;
    filter.velocity = filter.velocity + K1 * innovation;
    filter.accel_bias = filter.accel_bias + K2 * innovation;

    filter.P[0][0] = P00 - K0 * P10;
    filter.P[0][1] = P01 - K0 * P11;
    filter.P[0][2] = P02 - K0 * P12;
    filter.P[1][0] = P10 - K1 * P10;
    filter.P[1][1] = P11 - K1 * P11;
    filter.P[1][2] = P12 - K1 * P12;
    filter.P[2][0] = P20 - K2 * P10;
    filter.P[2][1] = P21 - K2 * P11;
    filter.P[2][2] = P22 - K2 * P12;
}

void z_velocity_filter_init(float process_noise_vel, float process_noise_bias, float measure_noise_tof, float accel_dt, float tof_dt)
{
    imu_data_t imu_data = attitude_get_imu_data();

    filter.position = 0.0f;
    filter.velocity = 0.0f;
    filter.accel_bias = 0.0f;

    filter.P[0][0] = 100.0f;
    filter.P[0][1] = 0.0f;
    filter.P[0][2] = 0.0f;
    filter.P[1][0] = 0.0f;
    filter.P[1][1] = 400.0f;
    filter.P[1][2] = 0.0f;
    filter.P[2][0] = 0.0f;
    filter.P[2][1] = 0.0f;
    filter.P[2][2] = 100.0f;

    filter.accel_vel = 0.0f;
    filter.tof_vel = 0.0f;

    filter.process_noise_vel = process_noise_vel;
    filter.process_noise_bias = process_noise_bias;
    filter.measure_noise_tof = measure_noise_tof;
    filter.accel_dt = accel_dt;
    filter.tof_dt = tof_dt;

    filter.init_gravity = sqrtf(imu_data.accel_x * imu_data.accel_x
                                + imu_data.accel_y * imu_data.accel_y
                                + imu_data.accel_z * imu_data.accel_z);

    filter.tof_last_pos = vl53l0x_read(device_get(DEVICE_VL53L0X), NULL);
    filter.position = filter.tof_last_pos;
}

void z_velocity_filter_update()
{
    float dt = filter.accel_dt;
    float dt2 = dt * dt;
    imu_data_t imu_data = attitude_get_imu_data();
    float roll_rad = attitude_get_roll() * DEG_TO_RAD_F;
    float pitch_rad = attitude_get_pitch() * DEG_TO_RAD_F;
    float cos_roll = cosf(roll_rad);
    float sin_roll = sinf(roll_rad);
    float cos_pitch = cosf(pitch_rad);
    float sin_pitch = sinf(pitch_rad);
    float accel_z_world = -sin_pitch * imu_data.accel_x
                        + sin_roll * cos_pitch * imu_data.accel_y
                        + cos_roll * cos_pitch * imu_data.accel_z;
    float accel_input = accel_z_world - filter.init_gravity;
    float accel = accel_input - filter.accel_bias;

    float position_pred = filter.position + filter.velocity * dt + 0.5f * accel * dt2;
    float velocity_pred = filter.velocity + accel * dt;
    float bias_pred = filter.accel_bias;

    float P00 = filter.P[0][0];
    float P01 = filter.P[0][1];
    float P02 = filter.P[0][2];
    float P10 = filter.P[1][0];
    float P11 = filter.P[1][1];
    float P12 = filter.P[1][2];
    float P20 = filter.P[2][0];
    float P21 = filter.P[2][1];
    float P22 = filter.P[2][2];
    float f02 = -0.5f * dt2;
    float f12 = -dt;
    float FP00 = P00 + dt * P10 + f02 * P20;
    float FP01 = P01 + dt * P11 + f02 * P21;
    float FP02 = P02 + dt * P12 + f02 * P22;
    float FP10 = P10 + f12 * P20;
    float FP11 = P11 + f12 * P21;
    float FP12 = P12 + f12 * P22;
    float FP20 = P20;
    float FP21 = P21;
    float FP22 = P22;
    float q_pos = 0.25f * filter.process_noise_vel * dt2;
    float q_vel = filter.process_noise_vel;
    float q_bias = filter.process_noise_bias;
    float P00_pred = FP00 + dt * FP01 + f02 * FP02 + q_pos;
    float P01_pred = FP01 + f12 * FP02;
    float P02_pred = FP02;
    float P10_pred = FP10 + dt * FP11 + f02 * FP12;
    float P11_pred = FP11 + f12 * FP12 + q_vel;
    float P12_pred = FP12;
    float P20_pred = FP20 + dt * FP21 + f02 * FP22;
    float P21_pred = FP21 + f12 * FP22;
    float P22_pred = FP22 + q_bias;
    uint8 tof_updated = 0;
    float tof_pos = vl53l0x_read(device_get(DEVICE_VL53L0X), &tof_updated);

    filter.accel_vel = velocity_pred;

    if (tof_updated)
    {
        float innovation;
        float S;
        float K0;
        float K1;
        float K2;

        filter.tof_vel = (tof_pos - filter.tof_last_pos) / filter.tof_dt;
        filter.tof_last_pos = tof_pos;

        innovation = tof_pos - position_pred;
        S = P00_pred + filter.measure_noise_tof;
        if (S < 0.1f)
        {
            S = 0.1f;
        }

        K0 = P00_pred / S;
        K1 = P10_pred / S;
        K2 = P20_pred / S;

        filter.position = position_pred + K0 * innovation;
        filter.velocity = velocity_pred + K1 * innovation;
        filter.accel_bias = bias_pred + K2 * innovation;

        filter.P[0][0] = (1.0f - K0) * P00_pred;
        filter.P[0][1] = (1.0f - K0) * P01_pred;
        filter.P[0][2] = (1.0f - K0) * P02_pred;
        filter.P[1][0] = P10_pred - K1 * P00_pred;
        filter.P[1][1] = P11_pred - K1 * P01_pred;
        filter.P[1][2] = P12_pred - K1 * P02_pred;
        filter.P[2][0] = P20_pred - K2 * P00_pred;
        filter.P[2][1] = P21_pred - K2 * P01_pred;
        filter.P[2][2] = P22_pred - K2 * P02_pred;

        // Add a low-weight TOF differentiated velocity correction so the
        // velocity state gains damping faster in the control loop.
        z_velocity_filter_correct_with_tof_velocity(filter.tof_vel);
    }
    else
    {
        filter.position = position_pred;
        filter.velocity = velocity_pred;
        filter.accel_bias = bias_pred;

        filter.P[0][0] = P00_pred;
        filter.P[0][1] = P01_pred;
        filter.P[0][2] = P02_pred;
        filter.P[1][0] = P10_pred;
        filter.P[1][1] = P11_pred;
        filter.P[1][2] = P12_pred;
        filter.P[2][0] = P20_pred;
        filter.P[2][1] = P21_pred;
        filter.P[2][2] = P22_pred;
    }

    z_velocity_filter_symmetrize_covariance();

    if (filter.accel_bias > 500.0f)
    {
        filter.accel_bias = 500.0f;
    }
    if (filter.accel_bias < -500.0f)
    {
        filter.accel_bias = -500.0f;
    }
}

float z_velocity_filter_read()
{
    if (multicore_mode)
    {
        if (z_velocity_refresh_remote_cache())
        {
            return remote_z_velocity.velocity;
        }
    }
    return filter.velocity;
}

float z_velocity_filter_read_accel()
{
    if (multicore_mode)
    {
        if (z_velocity_refresh_remote_cache())
        {
            return remote_z_velocity.velocity_accel;
        }
    }
    return filter.accel_vel;
}

float z_velocity_filter_read_tof()
{
    if (multicore_mode)
    {
        if (z_velocity_refresh_remote_cache())
        {
            return remote_z_velocity.velocity_tof;
        }
    }
    return filter.tof_vel;
}

float z_velocity_filter_read_bias()
{
    if (multicore_mode)
    {
        if (z_velocity_refresh_remote_cache())
        {
            return remote_z_velocity.bias;
        }
    }
    return filter.accel_bias;
}

void z_velocity_filter_set_multicore_mode(bool enable)
{
    multicore_mode = enable;
}
