#include "height.h"
#include "hal/imu/hal_imu.h"
#include "hal/tof/hal_tof.h"
#include "core/attitude/attitude.h"
#include "core/vert_estimator/vert_estimator.h"
#include "utils/phys_const.h"
#include "utils/utils.h"
#include <math.h>

typedef struct {
    pid_t velocity_controller, height_controller;
    float target_velocity, target_height;
    float actual_velocity, actual_height;
    float output_throttle;
    uint8 sensor_valid;
    filter_lp1_t velocity_lpf, velocity_d_lpf, height_lpf, height_d_lpf;
    filter_bw2_t velocity_bw2, velocity_d_bw2, height_d_bw2, height_bw2;
} height_controller_t;

static height_controller_t height_controller;

static bool height_read_vertical_acceleration(float *accel_mmss) {
    if (!accel_mmss) return false;

    imu_data_t  imu = hal_imu_read();
    attitude_t *att = attitude_get();

    float n = imu.accel_x * imu.accel_x + imu.accel_y * imu.accel_y + imu.accel_z * imu.accel_z;
    if (n < 1.0f) return false;

    float rr = att->roll  * DEG_TO_RAD_F, pr = att->pitch * DEG_TO_RAD_F;
    float cr = cosf(rr), sr = sinf(rr), cp = cosf(pr), sp = sinf(pr);

    float az = (-sp * imu.accel_x + sr * cp * imu.accel_y + cr * cp * imu.accel_z);
    *accel_mmss = (az - GRAVITY_MSS) * 1000.0f;
    return true;
}

void height_init(void) {
    filter_lp1_init(&height_controller.velocity_lpf,   0.5f);
    filter_lp1_init(&height_controller.velocity_d_lpf, 0.1f);
    filter_lp1_init(&height_controller.height_lpf,     0.1f);
    filter_lp1_init(&height_controller.height_d_lpf,   0.2f);
    filter_bw2_init(&height_controller.height_d_bw2,   100.0f, 5.0f);
    filter_bw2_init(&height_controller.velocity_bw2,   200.0f, 10.0f);
    filter_bw2_init(&height_controller.velocity_d_bw2, 200.0f, 30.0f);
    filter_bw2_init(&height_controller.height_bw2,     100.0f, 50.0f);
    height_controller.sensor_valid = 0U;
}

void height_reset(void) {
    pid_reset(&height_controller.velocity_controller);
    pid_reset(&height_controller.height_controller);
    height_controller.target_velocity = 0.0f;
    height_controller.actual_velocity = 0.0f;
    height_controller.actual_height   = 0.0f;
    height_controller.output_throttle = 0.0f;
    height_controller.velocity_lpf.last_out   = 0.0f;
    height_controller.velocity_d_lpf.last_out = 0.0f;
    height_controller.height_lpf.last_out     = 0.0f;
    height_controller.height_d_lpf.last_out   = 0.0f;
    height_controller.sensor_valid = 0U;
}

static void height_control_height(void) {
    tof_data_t tof = hal_tof_read();

    if (!tof.fresh) {
        height_controller.target_velocity = 0.0f;
        return;
    }
    if (tof.height >= HEIGHT_LIMIT_MM) {
        height_controller.target_velocity = 0.0f;
        return;
    }

    height_controller.actual_height = filter_bw2_calc(&height_controller.height_bw2, tof.height);
    float err   = height_controller.target_height - height_controller.actual_height;
    float d_err = filter_bw2_calc(&height_controller.height_d_bw2, -vert_estimator_velocity());

    height_controller.target_velocity = pid_calculate(&height_controller.height_controller, err, d_err);
}

static void height_control_velocity(void) {
    float measured_accel = 0.0f;
    float d_err;

    if (height_read_vertical_acceleration(&measured_accel))
        d_err = filter_bw2_calc(&height_controller.velocity_d_bw2, measured_accel);
    else
        d_err = 0.0f;

    height_controller.actual_velocity = filter_bw2_calc(&height_controller.velocity_bw2, vert_estimator_velocity());

    float err = height_controller.target_velocity - height_controller.actual_velocity;
    height_controller.output_throttle = pid_calculate(&height_controller.velocity_controller, err, -d_err);
}

void height_control_loop(void) {
    static uint16 tick_height, tick_velocity;

    if (++tick_height >= height_controller.height_controller.param.period
        || height_controller.height_controller.param.period == 0) {
        tick_height = 0;
        height_control_height();
    }
    if (++tick_velocity >= height_controller.velocity_controller.param.period
        || height_controller.velocity_controller.param.period == 0) {
        tick_velocity = 0;
        height_control_velocity();
    }
}

float height_get_throttle_output(void) { return height_controller.output_throttle; }

void height_set_target(float target_height) {
    CLAMP(target_height, 0.0f, HEIGHT_LIMIT_MM);
    height_controller.target_height = target_height;
}

float height_get_target(void) { return height_controller.target_height; }

void height_freeze(void) {
    pid_freeze(&height_controller.height_controller);
    pid_freeze(&height_controller.velocity_controller);
}

void height_thaw(void) {
    pid_thaw(&height_controller.height_controller);
    pid_thaw(&height_controller.velocity_controller);
}
