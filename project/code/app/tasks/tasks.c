#include "tasks.h"
#include "config.h"
#include "app/state/state.h"
#include "hal/imu/hal_imu.h"
#include "hal/motor/hal_motor.h"
#include "hal/tof/hal_tof.h"
#include "hal/uart/hal_uart.h"
#include "core/attitude/attitude.h"
#include "core/vert_estimator/vert_estimator.h"
#include "core/perception/perception.h"
#include "core/yaw_estimator/yaw_estimator.h"
#include "app/controller/mixer.h"

void tasks_init(void) {
    hal_imu_init(IMU_660RC_SFLP);
    hal_motor_init();
    hal_tof_init();
    hal_uart_init();

    attitude_init();
    vert_estimator_init(ZVEL_NOISE_VEL, ZVEL_NOISE_BIAS, ZVEL_NOISE_TOF,
                        ZVEL_PERIOD_ACCEL, ZVEL_PERIOD_TOF);
    perception_init();
    mixer_init();

    state_set_flag(0);
}

/* ── 1kHz ISR ── */
void task_flight_control(void) {
    if (!state_get_flag()) return;

    attitude_update();
    vert_estimator_tick();

    nav_state_t ns = {
        .q      = *(quat_t *)attitude_get()->q,
        .height = vert_estimator_position(),
    };
    yaw_est_update(&ns);

    /* 视觉数据到达立即处理 (vis_new 做门控, 无新数据时仅 IPC seqlock 读) */
    perception_update(&ns);

    mixer_control_loop();
}

void tasks_arm(void)   { state_set_flag(1); }
void tasks_disarm(void) { state_set_flag(0); }
