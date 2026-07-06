#include "tasks.h"
#include "config.h"
#include "zf_driver_pit.h"
#include "app/state/state.h"
#include "app/car_comm/car_comm.h"
#include "app/gcs_comm/gcs_comm.h"
#include "hal/imu/hal_imu.h"
#include "hal/motor/hal_motor.h"
#include "hal/tof/hal_tof.h"
#include "hal/uart/hal_uart.h"
#include "hal/imgb/hal_imgb.h"
#include "core/attitude/attitude.h"
#include "core/vert_estimator/vert_estimator.h"
#include "core/perception/perception.h"
#include "core/yaw_estimator/yaw_estimator.h"
#include "core/world_estimator/world_estimator.h"
#include "app/bearing/bearing.h"
#include "app/controller/mixer.h"
#include "app/controller/balance/balance.h"
#include "app/controller/turn/turn.h"
#include "app/controller/height/height.h"
#include "app/test/test.h"
#include <stdio.h>

volatile uint8 dbg_pending;
char dbg_line[128];

static bool task_test(void);   /* 前向声明 */

void tasks_init(void) {
    hal_motor_init();
    hal_imu_init(HW_IMU_TYPE);
    hal_tof_init();
    
    uart_init_ch(UART_CH_GCS, HW_GCS_UART_INDEX, HW_GCS_UART_BAUDRATE, HW_GCS_UART_TX, HW_GCS_UART_RX);
    uart_init_ch(UART_CH_CAR, HW_CAR_UART_INDEX, HW_CAR_UART_BAUDRATE, HW_CAR_UART_TX, HW_CAR_UART_RX);

    imgb_init(IMGB_CH_A, HW_IMGA_UART, HW_IMGA_BAUD, HW_IMGA_TX, HW_IMGA_RX);
    imgb_init(IMGB_CH_B, HW_IMGB_UART, HW_IMGB_BAUD, HW_IMGB_TX, HW_IMGB_RX);
    imgb_start(IMGB_CH_A);
    imgb_start(IMGB_CH_B);

    attitude_init();
    vert_estimator_init();
    perception_init();
    bearing_init();
    car_init();
    gcs_init();
    mix_init();
    test_init();

    state_set_flag(0);

    /* 强制从 gcs_param[] 同步到控制器, 解决 config.h 与 gcs 默认值不一致的问题 */
    gcs_param_dirty = 1;

    pit_ms_init(PIT_CH1, 1);   /* ── 最后启动 1kHz ISR, 避免预初始化竞态 ── */
}

void task_flight_control(void) {
    imu_data_t imu = hal_imu_read();   /* 每周期只读一次 */

    /* GCS: arm/disarm */
    {
        gcs_cmd_t cmd = gcs_get_cmd();
        if (cmd.armed  && !state_get_flag()) state_set_flag(1);
        if (!cmd.armed &&  state_get_flag()) state_set_flag(0);
    }

    attitude_update(&imu);

    vert_estimator_tick();
    {
        static uint16 tick;
        static uint32 frame;
        if (++tick >= 10) {   /* 100Hz CSV */
            tick = 0;
            frame++;
            const cam_v_ground_t *va = perception_v_ground(IMGB_CH_A);
            const cam_v_ground_t *vb = perception_v_ground(IMGB_CH_B);
            attitude_t *att = attitude_get();
            const vision_ray_t *ra = perception_raw_ray(IMGB_CH_A);
            const vision_ray_t *rb = perception_raw_ray(IMGB_CH_B);
            float yaw  = yaw_est_get() * RAD_TO_DEG_F;
            float yaw_o = yaw_est_last_obs() * RAD_TO_DEG_F;
            float wz   = yaw_est_wz();
            float alpha = bearing_v_alpha();
            float pn = bearing_pos_n(), pw = bearing_pos_w();
            uint8 hv = bearing_has_v();
            uint8 oa = imgb_online(IMGB_CH_A);
            uint8 ob = imgb_online(IMGB_CH_B);
            dbg_pending = snprintf(dbg_line, sizeof(dbg_line),
                "%lu,%.2f,%.2f,%.2f,%.3f,%.1f,%.1f,%.1f,%.1f,%.1f,"
                "%d,%.3f,%.3f,%.1f,%.1f,"
                "%d,%.3f,%.3f,%.1f,%.1f,%d\r\n",
                (unsigned long)frame, (double)yaw, (double)yaw_o, (double)alpha, (double)wz,
                (double)pn, (double)pw, (double)att->roll, (double)att->pitch,
                (double)vert_estimator_position(),
                oa, (double)ra->v_center.x, (double)ra->v_center.y,
                (double)va->vc_fwd, (double)va->vc_left,
                ob, (double)rb->v_center.x, (double)rb->v_center.y,
                (double)vb->vc_fwd, (double)vb->vc_left, hv) > 0;
        }
    }

    /* ── 上位机调参同步 ── */
    if (gcs_param_dirty) {
        gcs_param_dirty = 0;
        bal_sync_params();
        trn_sync_params();
        hgt_sync_params();
    }

    /* ── 视觉管线 (不解锁也跑) ── */
    {
        attitude_t *att = attitude_get();
        float gyro[3] = { imu.gyro_x, imu.gyro_y, imu.gyro_z };
        yaw_est_predict(att->q, gyro);
        {
            float acc[3] = { imu.accel_x, imu.accel_y, imu.accel_z };
            world_est_predict(LOOP_DT_1KHZ, att->q, acc);
        }
        perception_update(att->q, vert_estimator_position());
    }
    bearing_update();

    /* ── 测试 (独立于飞控, 不需要解锁) ── */
    if (task_test()) return;

    if (!state_get_flag()) { hal_motor_stop(); return; }

    /* 遥控目标 */
    {
        gcs_cmd_t cmd = gcs_get_cmd();
        bal_set(cmd.pitch, cmd.roll);
        trn_set(cmd.yaw_rate);
        hgt_set(cmd.throttle);
    }

    mix_loop(&imu);
}

/* ── 测试任务: 独立于飞控, 不解锁也能跑 ── */
static bool task_test(void) {
    int8 t = gcs_get_test();
    if (t == -2) test_stop();
    else if (t >= 0) test_start((uint8)t);

    if (!test_active()) return false;

    test_tick();
    return true;
}

