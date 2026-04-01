#ifndef VEL_ESTI_H
#define VEL_ESTI_H

#include "flow_handler.h"

// Global velocity estimator configuration.
// Only keep the parameters that directly affect sensor geometry,
// timing alignment, and Kalman tuning.
typedef struct {
    float accel_dt_s;                       // IMU prediction period
    float flow_dt_s;                        // Optical-flow update period
    float flow_delay_s;                     // Optical-flow latency relative to IMU

    float flow_rad_per_count;               // Optical-flow angular displacement per count
    float flow_rot_comp_pitch_from_pitch;   // Pitch gyro to flow pitch axis
    float flow_rot_comp_pitch_from_roll;    // Roll gyro to flow pitch axis
    float flow_rot_comp_roll_from_pitch;    // Pitch gyro to flow roll axis
    float flow_rot_comp_roll_from_roll;     // Roll gyro to flow roll axis

    float flow_offset_x_m;                  // Flow sensor offset from body origin, X
    float flow_offset_y_m;                  // Flow sensor offset from body origin, Y
    float flow_offset_z_m;                  // Flow sensor offset from body origin, Z
    flow_yaw_dir_e flow_yaw_dir;           // Flow sensor installation direction
} vel_esti_config_t;

void vel_esti_init(const vel_esti_config_t *config);
void vel_esti_update(void);

float vel_esti_get_z_pos(void);             // mm
float vel_esti_get_z_vel(void);             // mm/s
float vel_esti_get_x_vel(void);             // mm/s, North
float vel_esti_get_y_vel(void);             // mm/s, East
float vel_esti_get_pitch_vel(void);         // mm/s, body X (forward)
float vel_esti_get_roll_vel(void);          // mm/s, body Y (right)

#endif
