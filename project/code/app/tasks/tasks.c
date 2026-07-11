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
#define ATTITUDE_IEKF_ACCESS
#include "core/attitude/attitude.h"
#include "core/iekf/iekf.h"
#include "core/image/tracker.h"
#include "core/linalg/linalg.h"
#include "app/controller/mixer.h"
#include "app/controller/balance/balance.h"
#include "app/controller/turn/turn.h"
#include "app/controller/height/height.h"
#include "app/test/test.h"
#include "utils/phys_const.h"
#include "utils/utils.h"
#include <stdio.h>
#include <string.h>

volatile uint8 dbg_pending;
volatile uint8 aux_pending;
char dbg_line[128];

static imu_data_t g_imu;

/* ── 缓存 ── */
static vision_ray_t g_vis_a, g_vis_b;
static bool         g_vis_a_fresh, g_vis_b_fresh;
static tof_data_t   g_tof;

/* ═══════════════════════════════════════════════════════
 *  circles → world 简单投影 (ground z=0)
 *  复用 R_cam_to_body 旋转, IEKF 的 R+P 做射线-地面求交
 * ═══════════════════════════════════════════════════════ */

static float R_cam_body_a[9], R_cam_body_b[9];  /* cam→body 旋转, 预计算 */
static float p_cam_a[3], p_cam_b[3];             /* cam 在 body 系位置 */

static void precompute_cam_geom(void)
{
    static bool done;
    if (done) return;

    dh_camera_t ca = { CAM_A_THETA1_DEG, CAM_A_D1_CM, CAM_A_ALPHA_DEG,
                       CAM_A_A_CM, CAM_A_THETA2_DEG, CAM_A_D2_CM };
    dh_camera_t cb = { CAM_B_THETA1_DEG, CAM_B_D1_CM, CAM_B_ALPHA_DEG,
                       CAM_B_A_CM, CAM_B_THETA2_DEG, CAM_B_D2_CM };

    float T[16];
    dh_fk_camera(&ca, T);
    dh_extract_Rp(T, R_cam_body_a, p_cam_a);

    dh_fk_camera(&cb, T);
    dh_extract_Rp(T, R_cam_body_b, p_cam_b);

    done = true;
}

/* cam系射线 → body系 → world系 → ground交点 → world 2D */
static bool cam_ray_to_world(
    const float R_cb[9],        /* cam→body */
    const float p_cb[3],        /* cam position in body */
    const float R[9],           /* body→world, 行主序 */
    const float P[3],           /* world position */
    float rx, float ry,          /* cam ray */
    float *wx, float *wy)        /* 输出: world x,y */
{
    (void)p_cb;  /* cam安装偏移暂且忽略 (cm级, 相比3m距离影响<1°) */

    /* rz = +√(1−rx²−ry²) */
    float r2 = rx*rx + ry*ry;
    float rz = (r2 < 1.0f) ? sqrtf(1.0f - r2) : 0.0f;
    if (rz < 0.001f) return false;

    /* r_body = R_cb · [rx, ry, rz]  (R_cb 列主序: R[col*3+row]) */
    float rbx = R_cb[0]*rx + R_cb[3]*ry + R_cb[6]*rz;
    float rby = R_cb[1]*rx + R_cb[4]*ry + R_cb[7]*rz;
    float rbz = R_cb[2]*rx + R_cb[5]*ry + R_cb[8]*rz;

    /* r_world = R · r_body  (R 行主序: R[row*3+col]) */
    float rwx = R[0]*rbx + R[1]*rby + R[2]*rbz;
    float rwy = R[3]*rbx + R[4]*rby + R[5]*rbz;
    float rwz = R[6]*rbx + R[7]*rby + R[8]*rbz;

    if (fabsf(rwz) < 0.001f) return false;

    /* t = −Pz / rwz  (ground_z=0) */
    float t = -P[2] / rwz;
    if (t <= 0.0f) return false;

    *wx = P[0] + t*rwx;
    *wy = P[1] + t*rwy;
    return true;
}


/* ═══════════════════════════════════════════════════════
 *  初始化
 * ═══════════════════════════════════════════════════════ */

void tasks_init(void)
{
    hal_motor_init();
    hal_imu_init(HW_IMU_TYPE);
    hal_tof_init();

    uart_init_ch(UART_CH_GCS, HW_GCS_UART_INDEX, HW_GCS_UART_BAUDRATE, HW_GCS_UART_TX, HW_GCS_UART_RX);
    uart_init_ch(UART_CH_CAR, HW_CAR_UART_INDEX, HW_CAR_UART_BAUDRATE, HW_CAR_UART_TX, HW_CAR_UART_RX);

    attitude_init();                     /* 内部已初始化 IEKF */
    precompute_cam_geom();

    /* 双摄: 图像板 UART */
    imgb_init(IMGB_CH_A, HW_IMGA_UART, HW_IMGA_BAUD, HW_IMGA_TX, HW_IMGA_RX);
    imgb_init(IMGB_CH_B, HW_IMGB_UART, HW_IMGB_BAUD, HW_IMGB_TX, HW_IMGB_RX);
    imgb_start(IMGB_CH_A);
    imgb_start(IMGB_CH_B);

    tracker_init();        /* 目标点管理器 */
    car_init();
    gcs_init();
    mix_init();
    test_init();

    state_set_flag(0);
    gcs_param_dirty = 1;

    pit_ms_init(PIT_CH0,  1);   /* 1kHz: IMU + 姿态解算 */
    pit_ms_init(PIT_CH1,  1);   /* 1kHz: TOF 轮询 */
    pit_ms_init(PIT_CH2,  1);   /* 1kHz: 控制 */
    pit_ms_init(PIT_CH11, 1);   /* 1kHz: 视觉 poll + IEKF 观测更新 */
    pit_ms_init(PIT_CH10, 50);  /* 50Hz: GCS / 调参 / 调试 */
}

/* ═══════════════════════════════════════════════════════
 *  PIT_CH0 1kHz — IMU + 姿态解算 (IEKF 预测)
 * ═══════════════════════════════════════════════════════ */

void task_attitude(void)
{
    g_imu = hal_imu_read();
    attitude_update(&g_imu);             /* IEKF predict 在内部完成 */
}

/* ═══════════════════════════════════════════════════════
 *  PIT_CH1 1kHz — TOF 轮询
 * ═══════════════════════════════════════════════════════ */

void task_vert(void)
{
    /* TOF I2C 轮询 (hal_tof_callback) + 读取到 g_tof */
    tof_poll_req = 1;
    hal_tof_callback();
    hal_tof_read(&g_tof);
}

/* ═══════════════════════════════════════════════════════
 *  PIT_CH2 1kHz — 控制 + 混控输出
 * ═══════════════════════════════════════════════════════ */

void task_control(void)
{
    if (test_active()) return;
    mix_loop(&g_imu);
}

/* ═══════════════════════════════════════════════════════
 *  PIT_CH11 1kHz — 视觉 poll + IEKF 观测更新
 * ═══════════════════════════════════════════════════════ */

void task_perception(void)
{
    iekf_t *iekf = attitude_get_iekf();

    /* 1. 轮询图像板 */
    g_vis_a_fresh = imgb_poll(IMGB_CH_A, &g_vis_a);
    g_vis_b_fresh = imgb_poll(IMGB_CH_B, &g_vis_b);

    /* 2. 构造 IEKF 观测 */
    iekf_obs_t obs;
    iekf_obs_init(&obs);

    /* TOF 块 */
    iekf_tof_block(&obs, iekf, &g_tof);

    /* 视觉块 (V 视线 + V 切向) */
    car_state_t car = car_get();
    iekf_vision_block(&obs, iekf,
                      g_vis_a_fresh ? &g_vis_a : NULL,
                      g_vis_b_fresh ? &g_vis_b : NULL,
                      R_cam_body_a, R_cam_body_b,
                      &car);

    /* 侧向力块 */
    float gyro_norm = sqrtf(g_imu.gyro_x*g_imu.gyro_x
                          + g_imu.gyro_y*g_imu.gyro_y
                          + g_imu.gyro_z*g_imu.gyro_z);
    float as = attitude_get_acc_scale();
    iekf_lateral_block(&obs, iekf,
                       g_imu.accel_x * as, g_imu.accel_y * as, g_imu.accel_z * as,
                       gyro_norm);

    /* 3. 统一更新 */
    if (obs.n > 0)
        ie_kf_update(iekf, &obs);

    /* 4. circles → world → tracker (保留现有逻辑) */
    vec2f_t wc[TRACKER_MAX_POINTS * 2];
    uint8   total = 0;
    float   R_iew[9];
    memcpy(R_iew, iekf->x.R, sizeof(R_iew));

    for (uint8 ch = 0; ch < 2; ch++) {
        const vision_ray_t *vis = ch == 0 ? &g_vis_a : &g_vis_b;
        uint8 n = vis->circle_count;
        if (n > TRACKER_MAX_POINTS) n = TRACKER_MAX_POINTS;

        const float *R_cb = ch == 0 ? R_cam_body_a : R_cam_body_b;
        const float *p_cb = ch == 0 ? p_cam_a : p_cam_b;

        for (uint8 i = 0; i < n && total < (uint8)(sizeof(wc)/sizeof(wc[0])); i++) {
            float wx, wy;
            if (cam_ray_to_world(R_cb, p_cb, R_iew, iekf->x.P,
                                 vis->circles[i].x, vis->circles[i].y, &wx, &wy)) {
                wc[total].x = wx;  wc[total].y = wy;
                total++;
            }
        }
    }
    tracker_update(wc, total);
}

/* ═══════════════════════════════════════════════════════
 *  PIT_CH10 50Hz — GCS / 调参 / 调试 / CSV
 * ═══════════════════════════════════════════════════════ */

void task_aux(void)
{
    iekf_t *iekf = attitude_get_iekf();

    /* ── CSV 调试打印 ── */
    {
        static uint32 frame;
        frame++;

        attitude_t *att = attitude_get();
        float D = RAD_TO_DEG_F;
        float roll_d  = att->roll  * D;
        float pitch_d = att->pitch * D;
        float yaw_d   = att->yaw   * D;      /* 来自 IEKF R (含视觉yaw) */

        dbg_pending = snprintf(dbg_line, sizeof(dbg_line),
            "%lu,%.2f,%.2f,%.2f,"
            "%.2f,%.2f,%.2f,"
            "%.2f,%.2f,%.2f,"
            "%.2f,%d,%d\r\n",
            (unsigned long)frame,
            (double)roll_d, (double)pitch_d, (double)yaw_d,
            (double)iekf->x.P[0], (double)iekf->x.P[1], (double)iekf->x.P[2],
            (double)iekf->x.v[0], (double)iekf->x.v[1], (double)iekf->x.v[2],
            (double)(iekf->s.Sigma[2*IEKF_N+2]),   /* yaw variance 指示器 */
            g_vis_a.v_found, g_vis_b.v_found) > 0;
            ) > 0;
    }

    gcs_cmd_t cmd = gcs_get_cmd();
    uint8 armed = state_get_flag();

    /* ── 解锁/上锁 ── */
    if (cmd.armed && !armed) {
        test_stop();
        state_set_flag(1);
    }
    if (!cmd.armed && armed) {
        state_set_flag(0);
    }

    /* ── 调参同步 (无论解锁与否) ── */
    if (gcs_param_dirty) {
        gcs_param_dirty = 0;
        bal_sync_params();
        trn_sync_params();
        hgt_sync_params();
        hal_imu_sync();
    }

    /* ── 测试模式 (阻断飞控) ── */
    if (test_active()) { test_tick(); return; }

    if (armed) {
        /* ── 遥控目标 ── */
        bal_set(cmd.pitch, cmd.roll);
        trn_set(cmd.yaw_rate);
        hgt_set(gcs_param[PID_TARGET_HEIGHT]);
    }
}

/* ═══════════════════════════════════════════════════════
 *  API
 * ═══════════════════════════════════════════════════════ */

void tasks_arm(void)   { state_set_flag(1); }
void tasks_disarm(void) { state_set_flag(0); }
