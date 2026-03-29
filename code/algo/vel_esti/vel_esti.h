#ifndef VEL_ESTI_H
#define VEL_ESTI_H

#include "system/log/system_log.h"
#include "filter.h"
#include "flow_handler.h" // For FLOW_DIR enums if any

// ---------------------------------------------------------
// Velocity Estimator (Global Horizontal and Z Position)
// ---------------------------------------------------------

typedef struct {
    // Z-axis Kalman Filter params
    float process_noise_z_vel;
    float process_noise_z_bias;
    float measure_noise_tof;
    float dt_tof;            // TOF update period (s)

    // XY-axis Kalman Filter params
    float process_noise_xy_vel;
    float process_noise_xy_bias;

    // Optical Flow Config
    float scale_pitch;   // Pitch pixel scaling
    float scale_roll;    // Roll pixel scaling
    float delay_s;       // Delay to align optical flow with IMU
    float dt_ms;         // Optical flow task period (ms)
    float offset_x;      // Lens offset X from CoG
    float offset_y;      // Lens offset Y from CoG
    float offset_z;      // Lens offset Z from CoG
    int   yaw_dir;       // Yaw installation direction

    // Timing config
    float dt_accel;      // Prediction period (e.g. 0.002s for 500Hz)
} vel_esti_config_t;

void vel_esti_init(const vel_esti_config_t *config);
void vel_esti_update(void);      // Must be called at dt_accel (e.g., 2ms)

float vel_esti_get_z_pos(void);  // mm
float vel_esti_get_z_vel(void);  // mm/s

float vel_esti_get_x_vel(void);  // North Global Velocity (mm/s)
float vel_esti_get_y_vel(void);  // East Global Velocity (mm/s)

#endif
