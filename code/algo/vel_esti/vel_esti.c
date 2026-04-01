#include "vel_esti.h"

#include "attitude.h"
#include "device_manager.h"
#include "phys_const.h"
#include "pmw3901.h"
#include "tfmini.h"

#include <math.h>
#include <stdint.h>
#include <string.h>

#define ESTI_GYRO_BUF_SIZE                 (64)

#define ESTI_MIN_FLOW_HEIGHT_M             (0.03f)
#define ESTI_LAND_HEIGHT_M                 (0.05f)

#define ESTI_Z_ACCEL_Q                     (2.2f)
#define ESTI_Z_BIAS_Q                      (0.04f)
#define ESTI_Z_TOF_POS_R_BASE              (0.012f)
#define ESTI_Z_TOF_VEL_R_BASE              (0.045f)
#define ESTI_Z_TOF_VEL_R_GYRO_GAIN         (0.050f)
#define ESTI_Z_TOF_VEL_R_INNOV_GAIN        (1.20f)
#define ESTI_Z_ACCEL_ATTEN_GYRO_START      (0.60f)
#define ESTI_Z_ACCEL_ATTEN_GYRO_GAIN       (1.60f)
#define ESTI_Z_ACCEL_ATTEN_MIN             (0.08f)
#define ESTI_Z_ROT_DAMP_GYRO_START         (0.65f)
#define ESTI_Z_ROT_DAMP_ACC_MSS            (1.20f)
#define ESTI_Z_ROT_DAMP_HEIGHT_ERR_M       (0.03f)
#define ESTI_Z_ROT_DAMP_R_BASE             (0.020f)

#define ESTI_XY_ACCEL_Q                    (2.0f)
#define ESTI_XY_BIAS_Q                     (0.05f)
#define ESTI_XY_FLOW_VEL_R_BASE            (0.10f)
#define ESTI_XY_ACCEL_ATTEN_GYRO_START     (1.20f)
#define ESTI_XY_ACCEL_ATTEN_GYRO_GAIN      (0.80f)
#define ESTI_XY_ACCEL_ATTEN_MIN            (0.25f)

#define ESTI_TOF_HEIGHT_LPF_ALPHA          (0.20f)
#define ESTI_TOF_VEL_LPF_ALPHA             (0.35f)
#define ESTI_TOF_INNOV_DEADZONE_M          (0.003f)
#define ESTI_TOF_DEADZONE_R_BOOST          (0.08f)
#define ESTI_TOF_MIN_PROJECT_COS           (0.65f)
#define ESTI_TOF_MIN_UPDATE_COS            (0.90f)
#define ESTI_TOF_MAX_GYRO_SUM_RAD_S        (0.95f)
#define ESTI_TOF_TILT_R_GAIN               (0.30f)
#define ESTI_TOF_GYRO_R_GAIN               (0.015f)

#define ESTI_Z_STILL_GYRO_SUM_RAD_S        (0.35f)
#define ESTI_Z_STILL_ACC_MSS               (0.55f)
#define ESTI_Z_STILL_INNOV_M               (0.010f)
#define ESTI_Z_STILL_CONFIRM_COUNT         (4U)
#define ESTI_Z_STILL_VEL_R                 (0.004f)
#define ESTI_Z_LAND_VEL_R                  (0.0015f)
#define ESTI_Z_GRAVITY_LEARN_ALPHA         (0.012f)
#define ESTI_Z_GRAVITY_LEARN_COUNT         (10U)

#define ESTI_FLOW_SQUAL_MIN                (18U)
#define ESTI_FLOW_SQUAL_GOOD               (45U)
#define ESTI_FLOW_MIN_TILT_COS             (0.70f)
#define ESTI_FLOW_OBS_ALPHA                (0.35f)
#define ESTI_FLOW_ROT_SOFT_RAD_S           (0.80f)
#define ESTI_FLOW_ROT_REJECT_RAD_S         (2.20f)
#define ESTI_FLOW_TILT_GYRO_SOFT_RAD_S     (0.55f)
#define ESTI_FLOW_TILT_GYRO_REJECT_RAD_S   (1.10f)
#define ESTI_FLOW_RESIDUAL_RAD_THRESH      (0.012f)
#define ESTI_FLOW_RESIDUAL_R_GAIN          (6.00f)
#define ESTI_FLOW_VERTICAL_REJECT_MPS      (0.45f)
#define ESTI_FLOW_OBS_REJECT_MPS           (0.90f)
#define ESTI_FLOW_VERTICAL_R_GAIN          (1.00f)
#define ESTI_FLOW_TILT_R_GAIN              (0.45f)
#define ESTI_FLOW_STILL_GYRO_SUM_RAD_S     (0.45f)
#define ESTI_FLOW_STILL_ACC_MSS            (0.80f)
#define ESTI_FLOW_STILL_VEL_MPS            (0.06f)
#define ESTI_FLOW_STILL_CONFIRM_COUNT      (3U)
#define ESTI_FLOW_STILL_R                  (0.010f)
#define ESTI_FLOW_ROT_DAMP_R_BASE          (0.20f)

typedef struct {
    float pos_m;
    float vel_mps;
    float accel_bias_mps2;
    float P[3][3];
    float gravity_mps2;
    uint32_t last_tof_seq;
    uint8_t still_count;
} vel_esti_z_state_t;

typedef struct {
    float vel_mps;
    float accel_bias_mps2;
    float P[2][2];
} vel_esti_axis_state_t;

typedef struct {
    vel_esti_axis_state_t north;
    vel_esti_axis_state_t east;
    float obs_vel_n_mps;
    float obs_vel_e_mps;
    uint8_t still_count;
} vel_esti_xy_state_t;

static vel_esti_config_t cfg;
static vel_esti_z_state_t z_state;
static vel_esti_xy_state_t xy_state;

static float flow_height_m = 0.0f;
static float esti_time_s = 0.0f;
static float last_reliable_tof_height_m = 0.0f;
static float last_reliable_tof_time_s = 0.0f;
static float tof_vel_lpf_mps = 0.0f;
static uint8_t tof_vel_valid = 0U;
static float gyro_x_hist[ESTI_GYRO_BUF_SIZE];
static float gyro_y_hist[ESTI_GYRO_BUF_SIZE];
static float gyro_z_hist[ESTI_GYRO_BUF_SIZE];
static uint16_t gyro_hist_head = 0U;

static float vel_esti_abs_sum3(float x, float y, float z)
{
    return fabsf(x) + fabsf(y) + fabsf(z);
}

static float vel_esti_clamp_min(float value, float min_value)
{
    if (value < min_value) {
        return min_value;
    }
    return value;
}

static float vel_esti_compute_xy_accel_weight(float gyro_sum_rad_s)
{
    float weight = 1.0f;

    if (gyro_sum_rad_s > ESTI_XY_ACCEL_ATTEN_GYRO_START) {
        weight = 1.0f /
                 (1.0f + ESTI_XY_ACCEL_ATTEN_GYRO_GAIN *
                  (gyro_sum_rad_s - ESTI_XY_ACCEL_ATTEN_GYRO_START));
    }

    if (weight < ESTI_XY_ACCEL_ATTEN_MIN) {
        weight = ESTI_XY_ACCEL_ATTEN_MIN;
    }
    return weight;
}

static float vel_esti_compute_z_accel_weight(float gyro_sum_rad_s)
{
    float weight = 1.0f;

    if (gyro_sum_rad_s > ESTI_Z_ACCEL_ATTEN_GYRO_START) {
        weight = 1.0f /
                 (1.0f + ESTI_Z_ACCEL_ATTEN_GYRO_GAIN *
                  (gyro_sum_rad_s - ESTI_Z_ACCEL_ATTEN_GYRO_START));
    }

    if (weight < ESTI_Z_ACCEL_ATTEN_MIN) {
        weight = ESTI_Z_ACCEL_ATTEN_MIN;
    }
    return weight;
}

static void vel_esti_limit_axis_cov(float P[2][2])
{
    float sym = 0.5f * (P[0][1] + P[1][0]);
    P[0][1] = sym;
    P[1][0] = sym;

    if (P[0][0] < 0.001f) {
        P[0][0] = 0.001f;
    }
    if (P[1][1] < 0.001f) {
        P[1][1] = 0.001f;
    }
}

static void vel_esti_limit_z_cov(float P[3][3])
{
    float sym01 = 0.5f * (P[0][1] + P[1][0]);
    float sym02 = 0.5f * (P[0][2] + P[2][0]);
    float sym12 = 0.5f * (P[1][2] + P[2][1]);

    P[0][1] = sym01;
    P[1][0] = sym01;
    P[0][2] = sym02;
    P[2][0] = sym02;
    P[1][2] = sym12;
    P[2][1] = sym12;

    if (P[0][0] < 0.001f) {
        P[0][0] = 0.001f;
    }
    if (P[1][1] < 0.001f) {
        P[1][1] = 0.001f;
    }
    if (P[2][2] < 0.0005f) {
        P[2][2] = 0.0005f;
    }
}

static void vel_esti_push_gyro_sample(const imu_data_t *imu_data)
{
    gyro_x_hist[gyro_hist_head] = imu_data->gyro_x;
    gyro_y_hist[gyro_hist_head] = imu_data->gyro_y;
    gyro_z_hist[gyro_hist_head] = imu_data->gyro_z;
    gyro_hist_head = (uint16_t)((gyro_hist_head + 1U) % ESTI_GYRO_BUF_SIZE);
}

static void vel_esti_get_delayed_gyro_window(float *roll_delta_rad,
                                             float *pitch_delta_rad,
                                             float *gyro_x_avg_rad_s,
                                             float *gyro_y_avg_rad_s,
                                             float *gyro_z_avg_rad_s)
{
    int window_samples = (int)(cfg.flow_dt_s / cfg.accel_dt_s + 0.5f);
    int delay_samples = (int)(cfg.flow_delay_s / cfg.accel_dt_s + 0.5f);
    float sum_x = 0.0f;
    float sum_y = 0.0f;
    float sum_z = 0.0f;

    if (window_samples < 1) {
        window_samples = 1;
    }
    if (window_samples > (ESTI_GYRO_BUF_SIZE / 2)) {
        window_samples = ESTI_GYRO_BUF_SIZE / 2;
    }

    if (delay_samples < 0) {
        delay_samples = 0;
    }
    if (delay_samples > (ESTI_GYRO_BUF_SIZE - 1 - window_samples)) {
        delay_samples = ESTI_GYRO_BUF_SIZE - 1 - window_samples;
    }

    for (int i = 0; i < window_samples; i++) {
        int idx = (int)gyro_hist_head - 1 - delay_samples - i;
        while (idx < 0) {
            idx += ESTI_GYRO_BUF_SIZE;
        }
        sum_x += gyro_x_hist[idx];
        sum_y += gyro_y_hist[idx];
        sum_z += gyro_z_hist[idx];
    }

    if (roll_delta_rad != NULL) {
        *roll_delta_rad = sum_x * cfg.accel_dt_s;
    }
    if (pitch_delta_rad != NULL) {
        *pitch_delta_rad = sum_y * cfg.accel_dt_s;
    }
    if (gyro_x_avg_rad_s != NULL) {
        *gyro_x_avg_rad_s = sum_x / (float)window_samples;
    }
    if (gyro_y_avg_rad_s != NULL) {
        *gyro_y_avg_rad_s = sum_y / (float)window_samples;
    }
    if (gyro_z_avg_rad_s != NULL) {
        *gyro_z_avg_rad_s = sum_z / (float)window_samples;
    }
}

static void vel_esti_map_flow_counts(int16_t raw_x,
                                     int16_t raw_y,
                                     int16_t *roll_axis_counts,
                                     int16_t *pitch_axis_counts)
{
    int16_t rot_x = raw_x;
    int16_t rot_y = raw_y;

    if (cfg.flow_yaw_dir == FLOW_DIR_NEG_X_FWD) {
        rot_x = (int16_t)(-raw_y);
        rot_y = raw_x;
    } else if (cfg.flow_yaw_dir == FLOW_DIR_NEG_Y_FWD) {
        rot_x = (int16_t)(-raw_x);
        rot_y = (int16_t)(-raw_y);
    } else if (cfg.flow_yaw_dir == FLOW_DIR_POS_X_FWD) {
        rot_x = raw_y;
        rot_y = (int16_t)(-raw_x);
    }

    if (roll_axis_counts != NULL) {
        *roll_axis_counts = rot_x;
    }
    if (pitch_axis_counts != NULL) {
        *pitch_axis_counts = rot_y;
    }
}

static void vel_esti_compensate_flow_rotation(float flow_pitch_axis_rad,
                                              float flow_roll_axis_rad,
                                              float gyro_pitch_rad,
                                              float gyro_roll_rad,
                                              float *comp_pitch_axis_rad,
                                              float *comp_roll_axis_rad)
{
    float pitch_axis_gyro_rad =
        cfg.flow_rot_comp_pitch_from_pitch * gyro_pitch_rad +
        cfg.flow_rot_comp_pitch_from_roll * gyro_roll_rad;
    float roll_axis_gyro_rad =
        cfg.flow_rot_comp_roll_from_pitch * gyro_pitch_rad +
        cfg.flow_rot_comp_roll_from_roll * gyro_roll_rad;

    if (comp_pitch_axis_rad != NULL) {
        *comp_pitch_axis_rad = flow_pitch_axis_rad - pitch_axis_gyro_rad;
    }
    if (comp_roll_axis_rad != NULL) {
        *comp_roll_axis_rad = flow_roll_axis_rad - roll_axis_gyro_rad;
    }
}

static void vel_esti_predict_axis(vel_esti_axis_state_t *axis,
                                  float accel_input_mps2,
                                  float dt_s,
                                  float q_vel,
                                  float q_bias)
{
    float P00 = axis->P[0][0];
    float P01 = axis->P[0][1];
    float P10 = axis->P[1][0];
    float P11 = axis->P[1][1];

    axis->vel_mps += (accel_input_mps2 - axis->accel_bias_mps2) * dt_s;

    axis->P[0][0] = P00 - dt_s * P10 - dt_s * (P01 - dt_s * P11) + q_vel;
    axis->P[0][1] = P01 - dt_s * P11;
    axis->P[1][0] = P10 - dt_s * P11;
    axis->P[1][1] = P11 + q_bias;

    vel_esti_limit_axis_cov(axis->P);
}

static void vel_esti_correct_axis(vel_esti_axis_state_t *axis,
                                  float obs_vel_mps,
                                  float R_obs)
{
    float innov = obs_vel_mps - axis->vel_mps;
    float S = axis->P[0][0] + R_obs;
    float K0;
    float K1;
    float P00;
    float P01;
    float P10;
    float P11;

    if (S < 0.001f) {
        S = 0.001f;
    }

    K0 = axis->P[0][0] / S;
    K1 = axis->P[1][0] / S;

    axis->vel_mps += K0 * innov;
    axis->accel_bias_mps2 += K1 * innov;

    P00 = axis->P[0][0];
    P01 = axis->P[0][1];
    P10 = axis->P[1][0];
    P11 = axis->P[1][1];

    axis->P[0][0] = P00 - K0 * P00;
    axis->P[0][1] = P01 - K0 * P01;
    axis->P[1][0] = P10 - K1 * P00;
    axis->P[1][1] = P11 - K1 * P01;

    if (axis->accel_bias_mps2 > 20.0f) {
        axis->accel_bias_mps2 = 20.0f;
    }
    if (axis->accel_bias_mps2 < -20.0f) {
        axis->accel_bias_mps2 = -20.0f;
    }

    vel_esti_limit_axis_cov(axis->P);
}

static void vel_esti_predict_z(float accel_input_mps2,
                               float dt_s,
                               float q_vel,
                               float q_bias)
{
    float dt2 = dt_s * dt_s;
    float P00 = z_state.P[0][0];
    float P01 = z_state.P[0][1];
    float P02 = z_state.P[0][2];
    float P10 = z_state.P[1][0];
    float P11 = z_state.P[1][1];
    float P12 = z_state.P[1][2];
    float P20 = z_state.P[2][0];
    float P21 = z_state.P[2][1];
    float P22 = z_state.P[2][2];
    float accel_mps2 = accel_input_mps2 - z_state.accel_bias_mps2;
    float f02 = -0.5f * dt2;
    float f12 = -dt_s;
    float FP00;
    float FP01;
    float FP02;
    float FP10;
    float FP11;
    float FP12;
    float q_pos;

    z_state.pos_m += z_state.vel_mps * dt_s + 0.5f * accel_mps2 * dt2;
    z_state.vel_mps += accel_mps2 * dt_s;

    FP00 = P00 + dt_s * P10 + f02 * P20;
    FP01 = P01 + dt_s * P11 + f02 * P21;
    FP02 = P02 + dt_s * P12 + f02 * P22;
    FP10 = P10 + f12 * P20;
    FP11 = P11 + f12 * P21;
    FP12 = P12 + f12 * P22;

    q_pos = 0.25f * q_vel * dt2;

    z_state.P[0][0] = FP00 + dt_s * FP01 + f02 * FP02 + q_pos;
    z_state.P[0][1] = FP01 + f12 * FP02;
    z_state.P[0][2] = FP02;

    z_state.P[1][0] = FP10 + dt_s * FP11 + f02 * FP12;
    z_state.P[1][1] = FP11 + f12 * FP12 + q_vel;
    z_state.P[1][2] = FP12;

    z_state.P[2][0] = P20 + dt_s * P21 + f02 * P22;
    z_state.P[2][1] = P21 + f12 * P22;
    z_state.P[2][2] = P22 + q_bias;

    vel_esti_limit_z_cov(z_state.P);
}

static void vel_esti_correct_z_position(float obs_pos_m, float R_obs)
{
    float innov = obs_pos_m - z_state.pos_m;
    float S = z_state.P[0][0] + R_obs;
    float K0;
    float K1;
    float K2;
    float P00;
    float P01;
    float P02;

    if (S < 0.001f) {
        S = 0.001f;
    }

    K0 = z_state.P[0][0] / S;
    K1 = z_state.P[1][0] / S;
    K2 = z_state.P[2][0] / S;

    z_state.pos_m += K0 * innov;
    z_state.vel_mps += K1 * innov;
    z_state.accel_bias_mps2 += K2 * innov;

    P00 = z_state.P[0][0];
    P01 = z_state.P[0][1];
    P02 = z_state.P[0][2];

    z_state.P[0][0] -= K0 * P00;
    z_state.P[0][1] -= K0 * P01;
    z_state.P[0][2] -= K0 * P02;
    z_state.P[1][0] -= K1 * P00;
    z_state.P[1][1] -= K1 * P01;
    z_state.P[1][2] -= K1 * P02;
    z_state.P[2][0] -= K2 * P00;
    z_state.P[2][1] -= K2 * P01;
    z_state.P[2][2] -= K2 * P02;

    if (z_state.accel_bias_mps2 > 5.0f) {
        z_state.accel_bias_mps2 = 5.0f;
    }
    if (z_state.accel_bias_mps2 < -5.0f) {
        z_state.accel_bias_mps2 = -5.0f;
    }

    vel_esti_limit_z_cov(z_state.P);
}

static void vel_esti_correct_z_velocity(float obs_vel_mps, float R_obs)
{
    float innov = obs_vel_mps - z_state.vel_mps;
    float S = z_state.P[1][1] + R_obs;
    float K0;
    float K1;
    float K2;
    float P01;
    float P11;
    float P21;

    if (S < 0.001f) {
        S = 0.001f;
    }

    K0 = z_state.P[0][1] / S;
    K1 = z_state.P[1][1] / S;
    K2 = z_state.P[2][1] / S;

    z_state.pos_m += K0 * innov;
    z_state.vel_mps += K1 * innov;
    z_state.accel_bias_mps2 += K2 * innov;

    P01 = z_state.P[0][1];
    P11 = z_state.P[1][1];
    P21 = z_state.P[2][1];

    z_state.P[0][0] -= K0 * P01;
    z_state.P[0][1] -= K0 * P11;
    z_state.P[0][2] -= K0 * P21;
    z_state.P[1][0] -= K1 * P01;
    z_state.P[1][1] -= K1 * P11;
    z_state.P[1][2] -= K1 * P21;
    z_state.P[2][0] -= K2 * P01;
    z_state.P[2][1] -= K2 * P11;
    z_state.P[2][2] -= K2 * P21;

    if (z_state.accel_bias_mps2 > 5.0f) {
        z_state.accel_bias_mps2 = 5.0f;
    }
    if (z_state.accel_bias_mps2 < -5.0f) {
        z_state.accel_bias_mps2 = -5.0f;
    }

    vel_esti_limit_z_cov(z_state.P);
}

static uint8_t vel_esti_is_tof_reliable(float tilt_cos, float gyro_sum)
{
    if (tilt_cos < ESTI_TOF_MIN_UPDATE_COS) {
        return 0U;
    }
    if (gyro_sum > ESTI_TOF_MAX_GYRO_SUM_RAD_S) {
        return 0U;
    }
    return 1U;
}

static uint8_t vel_esti_is_z_still(const imu_data_t *imu_data,
                                   float acc_z_kinematic_mps2,
                                   float innov_abs_m)
{
    float gyro_sum = vel_esti_abs_sum3(imu_data->gyro_x, imu_data->gyro_y, imu_data->gyro_z);

    if (gyro_sum > ESTI_Z_STILL_GYRO_SUM_RAD_S) {
        return 0U;
    }
    if (fabsf(acc_z_kinematic_mps2) > ESTI_Z_STILL_ACC_MSS) {
        return 0U;
    }
    if (innov_abs_m > ESTI_Z_STILL_INNOV_M) {
        return 0U;
    }
    return 1U;
}

static uint8_t vel_esti_is_xy_still(const imu_data_t *imu_data,
                                    float acc_n_mps2,
                                    float acc_e_mps2,
                                    float obs_vel_n_mps,
                                    float obs_vel_e_mps)
{
    float gyro_sum = vel_esti_abs_sum3(imu_data->gyro_x, imu_data->gyro_y, imu_data->gyro_z);

    if (gyro_sum > ESTI_FLOW_STILL_GYRO_SUM_RAD_S) {
        return 0U;
    }
    if (fabsf(acc_n_mps2) > ESTI_FLOW_STILL_ACC_MSS || fabsf(acc_e_mps2) > ESTI_FLOW_STILL_ACC_MSS) {
        return 0U;
    }
    if (fabsf(obs_vel_n_mps) > ESTI_FLOW_STILL_VEL_MPS || fabsf(obs_vel_e_mps) > ESTI_FLOW_STILL_VEL_MPS) {
        return 0U;
    }
    return 1U;
}

void vel_esti_init(const vel_esti_config_t *config)
{
    imu_data_t imu_data;

    memset(&cfg, 0, sizeof(cfg));
    if (config != NULL) {
        cfg = *config;
    }

    if (cfg.accel_dt_s <= 0.0f) {
        cfg.accel_dt_s = 0.002f;
    }
    if (cfg.flow_dt_s <= 0.0f) {
        cfg.flow_dt_s = 0.010f;
    }
    if (cfg.flow_delay_s < 0.0f) {
        cfg.flow_delay_s = 0.0f;
    }
    if (cfg.flow_rad_per_count <= 0.0f) {
        cfg.flow_rad_per_count = 0.0025f;
    }

    memset(&z_state, 0, sizeof(z_state));
    memset(&xy_state, 0, sizeof(xy_state));
    memset(gyro_x_hist, 0, sizeof(gyro_x_hist));
    memset(gyro_y_hist, 0, sizeof(gyro_y_hist));
    memset(gyro_z_hist, 0, sizeof(gyro_z_hist));

    z_state.P[0][0] = 0.10f;
    z_state.P[1][1] = 0.35f;
    z_state.P[2][2] = 0.08f;

    xy_state.north.P[0][0] = 1.0f;
    xy_state.north.P[1][1] = 1.0f;
    xy_state.east.P[0][0] = 1.0f;
    xy_state.east.P[1][1] = 1.0f;

    imu_data = attitude_get_imu_data();
    z_state.gravity_mps2 = sqrtf(imu_data.accel_x * imu_data.accel_x +
                                 imu_data.accel_y * imu_data.accel_y +
                                 imu_data.accel_z * imu_data.accel_z);
    if (z_state.gravity_mps2 < 8.0f || z_state.gravity_mps2 > 11.0f) {
        z_state.gravity_mps2 = GRAVITY_MSS;
    }

    flow_height_m = 0.0f;
    esti_time_s = 0.0f;
    last_reliable_tof_height_m = 0.0f;
    last_reliable_tof_time_s = 0.0f;
    tof_vel_lpf_mps = 0.0f;
    tof_vel_valid = 0U;
    gyro_hist_head = 0U;
}

void vel_esti_update(void)
{
    float dt_s = cfg.accel_dt_s;
    imu_data_t imu_data = attitude_get_imu_data();
    float roll_rad = attitude_get_roll() * DEG_TO_RAD_F;
    float pitch_rad = attitude_get_pitch() * DEG_TO_RAD_F;
    float yaw_rad = attitude_get_yaw() * DEG_TO_RAD_F;
    float cr = cosf(roll_rad);
    float sr = sinf(roll_rad);
    float cp = cosf(pitch_rad);
    float sp = sinf(pitch_rad);
    float cy = cosf(yaw_rad);
    float sy = sinf(yaw_rad);
    float acc_n_mps2;
    float acc_e_mps2;
    float acc_z_world_mps2;
    float acc_z_kinematic_mps2;
    float q_z_vel;
    float q_z_bias;
    float q_xy_vel;
    float q_xy_bias;
    float gyro_sum_rad_s;
    float tilt_gyro_sum_rad_s;
    float z_accel_weight;
    float xy_accel_weight;

    esti_time_s += dt_s;
    vel_esti_push_gyro_sample(&imu_data);

    acc_n_mps2 = (cp * cy) * imu_data.accel_x +
                 (sr * sp * cy - cr * sy) * imu_data.accel_y +
                 (cr * sp * cy + sr * sy) * imu_data.accel_z;

    acc_e_mps2 = (cp * sy) * imu_data.accel_x +
                 (sr * sp * sy + cr * cy) * imu_data.accel_y +
                 (cr * sp * sy - sr * cy) * imu_data.accel_z;

    acc_z_world_mps2 = (-sp) * imu_data.accel_x +
                       (sr * cp) * imu_data.accel_y +
                       (cr * cp) * imu_data.accel_z;

    acc_z_kinematic_mps2 = acc_z_world_mps2 - z_state.gravity_mps2;

    gyro_sum_rad_s = vel_esti_abs_sum3(imu_data.gyro_x, imu_data.gyro_y, imu_data.gyro_z);
    tilt_gyro_sum_rad_s = fabsf(imu_data.gyro_x) + fabsf(imu_data.gyro_y);
    z_accel_weight = vel_esti_compute_z_accel_weight(gyro_sum_rad_s);
    xy_accel_weight = vel_esti_compute_xy_accel_weight(gyro_sum_rad_s);

    q_z_vel = ESTI_Z_ACCEL_Q * dt_s;
    q_z_bias = ESTI_Z_BIAS_Q * dt_s;
    q_xy_vel = ESTI_XY_ACCEL_Q * dt_s;
    q_xy_bias = ESTI_XY_BIAS_Q * dt_s;

    vel_esti_predict_z(acc_z_kinematic_mps2 * z_accel_weight, dt_s, q_z_vel, q_z_bias);
    vel_esti_predict_axis(&xy_state.north, acc_n_mps2 * xy_accel_weight, dt_s, q_xy_vel, q_xy_bias);
    vel_esti_predict_axis(&xy_state.east, acc_e_mps2 * xy_accel_weight, dt_s, q_xy_vel, q_xy_bias);

    {
        device_handle_t *tof_handle = device_get(DEVICE_TFMINI);
        if (tof_handle != NULL && tof_handle->device != NULL) {
            uint32_t current_seq = tfmini_get_seq(tof_handle);
            if (current_seq != 0U && current_seq != z_state.last_tof_seq) {
                uint16_t raw_dist_mm = tfmini_read(tof_handle, NULL);
                if (raw_dist_mm > 0U) {
                    float slant_range_m = (float)raw_dist_mm / 1000.0f;
                    float tilt_cos_raw = fabsf(cr * cp);
                    float tilt_cos_proj = vel_esti_clamp_min(tilt_cos_raw, ESTI_TOF_MIN_PROJECT_COS);
                    float tof_height_m = slant_range_m * tilt_cos_proj;
                    float gyro_sum = gyro_sum_rad_s;
                    float innov_abs_m = fabsf(tof_height_m - z_state.pos_m);
                    uint8_t tof_reliable = vel_esti_is_tof_reliable(tilt_cos_raw, gyro_sum);
                    float R_tof = ESTI_Z_TOF_POS_R_BASE +
                                  ESTI_TOF_TILT_R_GAIN * (1.0f - tilt_cos_raw) +
                                  ESTI_TOF_GYRO_R_GAIN * gyro_sum;

                    if (innov_abs_m < ESTI_TOF_INNOV_DEADZONE_M) {
                        R_tof += ESTI_TOF_DEADZONE_R_BOOST;
                    }
                    if (tof_reliable) {
                        vel_esti_correct_z_position(tof_height_m, R_tof);

                        if (tof_vel_valid != 0U) {
                            float tof_dt_s = esti_time_s - last_reliable_tof_time_s;
                            if (tof_dt_s > 0.003f) {
                                float raw_tof_vel_mps = (tof_height_m - last_reliable_tof_height_m) / tof_dt_s;
                                float tof_vel_R = ESTI_Z_TOF_VEL_R_BASE +
                                                  ESTI_Z_TOF_VEL_R_GYRO_GAIN * gyro_sum +
                                                  ESTI_Z_TOF_VEL_R_INNOV_GAIN * innov_abs_m;

                                tof_vel_lpf_mps += ESTI_TOF_VEL_LPF_ALPHA * (raw_tof_vel_mps - tof_vel_lpf_mps);
                                vel_esti_correct_z_velocity(tof_vel_lpf_mps, tof_vel_R);
                            }
                        } else {
                            tof_vel_lpf_mps = 0.0f;
                            tof_vel_valid = 1U;
                        }

                        if (flow_height_m <= 0.01f) {
                            flow_height_m = tof_height_m;
                        } else {
                            flow_height_m += ESTI_TOF_HEIGHT_LPF_ALPHA * (tof_height_m - flow_height_m);
                        }

                        last_reliable_tof_height_m = tof_height_m;
                        last_reliable_tof_time_s = esti_time_s;
                        tof_vel_valid = 1U;

                        if (vel_esti_is_z_still(&imu_data, acc_z_kinematic_mps2, innov_abs_m)) {
                            if (z_state.still_count < 255U) {
                                z_state.still_count++;
                            }
                        } else {
                            z_state.still_count = 0U;
                        }
                    } else {
                        tof_vel_valid = 0U;
                        tof_vel_lpf_mps = 0.0f;
                        z_state.still_count = 0U;
                    }

                    if (z_state.still_count >= ESTI_Z_GRAVITY_LEARN_COUNT) {
                        z_state.gravity_mps2 += ESTI_Z_GRAVITY_LEARN_ALPHA *
                                                (acc_z_world_mps2 - z_state.gravity_mps2);
                    }
                }

                z_state.last_tof_seq = current_seq;
            }
        }
    }

    if (flow_height_m > ESTI_MIN_FLOW_HEIGHT_M &&
        tilt_gyro_sum_rad_s > ESTI_Z_ROT_DAMP_GYRO_START &&
        fabsf(acc_z_kinematic_mps2) < ESTI_Z_ROT_DAMP_ACC_MSS &&
        fabsf(z_state.pos_m - flow_height_m) < ESTI_Z_ROT_DAMP_HEIGHT_ERR_M) {
        float rot_damp_R = ESTI_Z_ROT_DAMP_R_BASE + 0.03f * tilt_gyro_sum_rad_s;
        vel_esti_correct_z_velocity(0.0f, rot_damp_R);
    }

    if (z_state.pos_m < ESTI_LAND_HEIGHT_M) {
        vel_esti_correct_z_velocity(0.0f, ESTI_Z_LAND_VEL_R);
    } else if (z_state.still_count >= ESTI_Z_STILL_CONFIRM_COUNT) {
        vel_esti_correct_z_velocity(0.0f, ESTI_Z_STILL_VEL_R);
    }

    {
        device_handle_t *flow_handle = device_get(DEVICE_PMW3901);
        if (flow_handle != NULL && flow_handle->device != NULL) {
            uint8_t flow_updated = 0U;
            pmw3901_data_t flow_data = pmw3901_read(flow_handle, &flow_updated);

            if (flow_updated) {
                if (z_state.pos_m < ESTI_LAND_HEIGHT_M) {
                    xy_state.obs_vel_n_mps = 0.0f;
                    xy_state.obs_vel_e_mps = 0.0f;
                    xy_state.still_count = ESTI_FLOW_STILL_CONFIRM_COUNT;
                    vel_esti_correct_axis(&xy_state.north, 0.0f, 0.001f);
                    vel_esti_correct_axis(&xy_state.east, 0.0f, 0.001f);
                } else {
                    int16_t roll_axis_counts = 0;
                    int16_t pitch_axis_counts = 0;
                    float flow_pitch_axis_rad;
                    float flow_roll_axis_rad;
                    float imu_roll_delta_rad = 0.0f;
                    float imu_pitch_delta_rad = 0.0f;
                    float gyro_x_avg_rad_s = 0.0f;
                    float gyro_y_avg_rad_s = 0.0f;
                    float gyro_z_avg_rad_s = 0.0f;
                    float comp_pitch_axis_rad = 0.0f;
                    float comp_roll_axis_rad = 0.0f;
                    float flow_scale_height_m = (flow_height_m > ESTI_MIN_FLOW_HEIGHT_M) ? flow_height_m : z_state.pos_m;
                    float body_vel_x_mps;
                    float body_vel_y_mps;
                    float lever_pitch_mps;
                    float lever_roll_mps;
                    float obs_vel_n_mps;
                    float obs_vel_e_mps;
                    float pred_body_vel_x_mps;
                    float pred_body_vel_y_mps;
                    float pred_comp_pitch_axis_rad = 0.0f;
                    float pred_comp_roll_axis_rad = 0.0f;
                    float comp_residual_mag;
                    float obs_speed_mag;
                    float tilt_cos = fabsf(cr * cp);
                    float gyro_sum = vel_esti_abs_sum3(imu_data.gyro_x, imu_data.gyro_y, imu_data.gyro_z);
                    float tilt_gyro_sum = fabsf(imu_data.gyro_x) + fabsf(imu_data.gyro_y);
                    uint8_t flow_reliable = 1U;

                    flow_scale_height_m = vel_esti_clamp_min(flow_scale_height_m, ESTI_MIN_FLOW_HEIGHT_M);

                    vel_esti_map_flow_counts(flow_data.delta_x,
                                             flow_data.delta_y,
                                             &roll_axis_counts,
                                             &pitch_axis_counts);

                    flow_pitch_axis_rad = (float)pitch_axis_counts * cfg.flow_rad_per_count;
                    flow_roll_axis_rad = (float)roll_axis_counts * cfg.flow_rad_per_count;

                    vel_esti_get_delayed_gyro_window(&imu_roll_delta_rad,
                                                     &imu_pitch_delta_rad,
                                                     &gyro_x_avg_rad_s,
                                                     &gyro_y_avg_rad_s,
                                                     &gyro_z_avg_rad_s);

                    vel_esti_compensate_flow_rotation(flow_pitch_axis_rad,
                                                      flow_roll_axis_rad,
                                                      imu_pitch_delta_rad,
                                                      imu_roll_delta_rad,
                                                      &comp_pitch_axis_rad,
                                                      &comp_roll_axis_rad);

                    body_vel_x_mps = (comp_pitch_axis_rad / cfg.flow_dt_s) * flow_scale_height_m;
                    body_vel_y_mps = (comp_roll_axis_rad / cfg.flow_dt_s) * flow_scale_height_m;

                    lever_pitch_mps = gyro_y_avg_rad_s * cfg.flow_offset_z_m -
                                      gyro_z_avg_rad_s * cfg.flow_offset_y_m;
                    lever_roll_mps = gyro_z_avg_rad_s * cfg.flow_offset_x_m -
                                     gyro_x_avg_rad_s * cfg.flow_offset_z_m;

                    body_vel_x_mps -= lever_pitch_mps;
                    body_vel_y_mps -= lever_roll_mps;

                    obs_vel_n_mps = cy * body_vel_x_mps - sy * body_vel_y_mps;
                    obs_vel_e_mps = sy * body_vel_x_mps + cy * body_vel_y_mps;

                    pred_body_vel_x_mps = cy * xy_state.north.vel_mps + sy * xy_state.east.vel_mps;
                    pred_body_vel_y_mps = -sy * xy_state.north.vel_mps + cy * xy_state.east.vel_mps;

                    pred_comp_pitch_axis_rad = pred_body_vel_x_mps * cfg.flow_dt_s / flow_scale_height_m;
                    pred_comp_roll_axis_rad = pred_body_vel_y_mps * cfg.flow_dt_s / flow_scale_height_m;

                    comp_residual_mag = fabsf(comp_pitch_axis_rad - pred_comp_pitch_axis_rad) +
                                        fabsf(comp_roll_axis_rad - pred_comp_roll_axis_rad);
                    obs_speed_mag = fabsf(obs_vel_n_mps) + fabsf(obs_vel_e_mps);

                    if (flow_data.squal < ESTI_FLOW_SQUAL_MIN ||
                        tilt_cos < ESTI_FLOW_MIN_TILT_COS ||
                        gyro_sum > ESTI_FLOW_ROT_REJECT_RAD_S ||
                        tilt_gyro_sum > ESTI_FLOW_TILT_GYRO_REJECT_RAD_S) {
                        flow_reliable = 0U;
                    }
                    if ((gyro_sum > ESTI_FLOW_ROT_SOFT_RAD_S ||
                         tilt_gyro_sum > ESTI_FLOW_TILT_GYRO_SOFT_RAD_S) &&
                        comp_residual_mag > ESTI_FLOW_RESIDUAL_RAD_THRESH) {
                        flow_reliable = 0U;
                    }
                    if ((gyro_sum > ESTI_FLOW_ROT_SOFT_RAD_S ||
                         tilt_gyro_sum > ESTI_FLOW_TILT_GYRO_SOFT_RAD_S) &&
                        fabsf(z_state.vel_mps) > ESTI_FLOW_VERTICAL_REJECT_MPS) {
                        flow_reliable = 0U;
                    }
                    if ((gyro_sum > ESTI_FLOW_ROT_SOFT_RAD_S ||
                         tilt_gyro_sum > ESTI_FLOW_TILT_GYRO_SOFT_RAD_S) &&
                        obs_speed_mag > ESTI_FLOW_OBS_REJECT_MPS) {
                        flow_reliable = 0U;
                    }

                    if (flow_reliable) {
                        float quality_penalty = 0.0f;
                        float gyro_penalty;
                        float vertical_penalty = ESTI_FLOW_VERTICAL_R_GAIN * fabsf(z_state.vel_mps);
                        float tilt_penalty = ESTI_FLOW_TILT_R_GAIN * tilt_gyro_sum * tilt_gyro_sum;
                        float residual_penalty = ESTI_FLOW_RESIDUAL_R_GAIN * comp_residual_mag;
                        float R_flow;

                        xy_state.obs_vel_n_mps += ESTI_FLOW_OBS_ALPHA * (obs_vel_n_mps - xy_state.obs_vel_n_mps);
                        xy_state.obs_vel_e_mps += ESTI_FLOW_OBS_ALPHA * (obs_vel_e_mps - xy_state.obs_vel_e_mps);

                        if (flow_data.squal < ESTI_FLOW_SQUAL_GOOD) {
                            quality_penalty = 0.8f *
                                (float)(ESTI_FLOW_SQUAL_GOOD - flow_data.squal) /
                                (float)ESTI_FLOW_SQUAL_GOOD;
                        }

                        gyro_penalty = 0.20f * gyro_sum * gyro_sum;
                        R_flow = ESTI_XY_FLOW_VEL_R_BASE +
                                 0.18f * flow_scale_height_m +
                                 quality_penalty +
                                 gyro_penalty +
                                 tilt_penalty +
                                 vertical_penalty +
                                 residual_penalty;

                        vel_esti_correct_axis(&xy_state.north, xy_state.obs_vel_n_mps, R_flow);
                        vel_esti_correct_axis(&xy_state.east, xy_state.obs_vel_e_mps, R_flow);

                        if (vel_esti_is_xy_still(&imu_data,
                                                 acc_n_mps2,
                                                 acc_e_mps2,
                                                 xy_state.obs_vel_n_mps,
                                                 xy_state.obs_vel_e_mps)) {
                            if (xy_state.still_count < 255U) {
                                xy_state.still_count++;
                            }
                        } else {
                            xy_state.still_count = 0U;
                        }
                    } else {
                        if (tilt_gyro_sum > ESTI_FLOW_TILT_GYRO_SOFT_RAD_S &&
                            fabsf(z_state.vel_mps) < ESTI_FLOW_VERTICAL_REJECT_MPS) {
                            float rot_damp_R = ESTI_FLOW_ROT_DAMP_R_BASE + 0.25f * tilt_gyro_sum;
                            vel_esti_correct_axis(&xy_state.north, 0.0f, rot_damp_R);
                            vel_esti_correct_axis(&xy_state.east, 0.0f, rot_damp_R);
                        }
                        xy_state.still_count = 0U;
                    }
                }
            }
        }
    }

    if (xy_state.still_count >= ESTI_FLOW_STILL_CONFIRM_COUNT && z_state.pos_m > ESTI_LAND_HEIGHT_M) {
        vel_esti_correct_axis(&xy_state.north, 0.0f, ESTI_FLOW_STILL_R);
        vel_esti_correct_axis(&xy_state.east, 0.0f, ESTI_FLOW_STILL_R);
    }

    if (z_state.pos_m < 0.0f) {
        z_state.pos_m = 0.0f;
    }
    if (flow_height_m < 0.0f) {
        flow_height_m = 0.0f;
    }
}

float vel_esti_get_z_pos(void)
{
    return z_state.pos_m * 1000.0f;
}

float vel_esti_get_z_vel(void)
{
    return z_state.vel_mps * 1000.0f;
}

float vel_esti_get_x_vel(void)
{
    return xy_state.north.vel_mps * 1000.0f;
}

float vel_esti_get_y_vel(void)
{
    return xy_state.east.vel_mps * 1000.0f;
}

float vel_esti_get_pitch_vel(void)
{
    float yaw_rad = attitude_get_yaw() * DEG_TO_RAD_F;
    float cy = cosf(yaw_rad);
    float sy = sinf(yaw_rad);

    return (cy * xy_state.north.vel_mps + sy * xy_state.east.vel_mps) * 1000.0f;
}

float vel_esti_get_roll_vel(void)
{
    float yaw_rad = attitude_get_yaw() * DEG_TO_RAD_F;
    float cy = cosf(yaw_rad);
    float sy = sinf(yaw_rad);

    return (-sy * xy_state.north.vel_mps + cy * xy_state.east.vel_mps) * 1000.0f;
}
