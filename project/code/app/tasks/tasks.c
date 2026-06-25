#include "tasks.h"
#include "app/state/state.h"
#include "app/car_comm/car_comm.h"
#include "app/gcs_comm/gcs_comm.h"
#include "hal/imu/hal_imu.h"
#include "hal/motor/hal_motor.h"
#include "hal/tof/hal_tof.h"
#include "hal/uart/hal_uart.h"
#include "core/attitude/attitude.h"
#include "core/vert_estimator/vert_estimator.h"
#include "core/perception/perception.h"
#include "core/yaw_estimator/yaw_estimator.h"
#include "app/controller/mixer.h"
#include "app/controller/balance/balance.h"
#include "app/controller/turn/turn.h"
#include "app/controller/height/height.h"

void tasks_init(void) {
    hal_imu_init(IMU_660RC_SFLP);
    hal_motor_init();
    hal_tof_init();
    hal_uart_init();

    attitude_init();
    vert_estimator_init(0.01f, 0.001f, 4.0f, 1, 20);
    perception_init();
    car_comm_init();
    gcs_comm_init();
    mixer_init();

    state_set_flag(0);
}

/* ── 1kHz ISR ── */
void task_flight_control(void) {
    static uint16 telem_div;

    /* GCS 指令: 解锁/上锁 + 遥控姿态 */
    {
        gcs_cmd_t gcs = gcs_comm_get_cmd();
        if (gcs.armed  && !state_get_flag()) state_set_flag(1);
        if (!gcs.armed &&  state_get_flag()) state_set_flag(0);
        balance_set_target(gcs.pitch, gcs.roll);
        turn_set_target(gcs.yaw_rate);
        height_set_target(gcs.throttle);
    }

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

    /* 20Hz 遥测 */
    if (++telem_div >= 50) {
        telem_div = 0;
        gcs_comm_send_telem(
            attitude_get()->roll,
            attitude_get()->pitch,
            yaw_est_get(),
            vert_estimator_position());
    }
}

void tasks_arm(void)   { state_set_flag(1); }
void tasks_disarm(void) { state_set_flag(0); }
