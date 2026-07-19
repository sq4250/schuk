#include "bearing.h"
#include "config.h"
#include "utils/phys_const.h"
#include "app/gcs_comm/gcs_comm.h"
#include "core/perception/perception.h"
#include "core/attitude/attitude.h"
#include "core/yaw_estimator/yaw_estimator.h"
#include "core/ab_vel/ab_vel.h"
#include "core/flow_vel/flow_vel.h"
#include "core/image/projection.h"
#include "core/image/tracker.h"
#include "core/beacon/beacon_manager.h"
#include "core/beacon/beacon_state.h"
#include "core/beacon/beacon_waypoint.h"
#include <math.h>

/* ── 车 INS 状态 (task_car 20Hz 写入, bearing 1kHz 读取) ── */
volatile float g_car_n_cm, g_car_w_cm;
extern volatile float g_car_theta;
extern volatile bool  g_car_theta_valid;

/* ═══════════════════════════════════════════════════════════════
 *  bearing — 视觉融合 + α-β 滤波 (内嵌, 100Hz)
 *
 *  perception 投影 → α-β 平滑 → yaw + world + tracker
 * ═══════════════════════════════════════════════════════════════ */

static float wrap_pi(float a) {
    while (a >  PI_F) a -= 2.0f * PI_F;
    while (a < -PI_F) a += 2.0f * PI_F;
    return a;
}
static const float V_YAW_OFF = V_YAW_OFFSET_DEG * (PI_F / 180.0f);

static float s_yaw_obs, s_alpha, s_vc_fwd, s_vc_left, s_pos_n, s_pos_w;
static uint8 s_has_v, s_circles_fed;

void bearing_init(void) {
    yaw_est_init();
    tracker_init();
    flow_vel_init(perception_get_R_c2b(IMGB_CH_A), 5.0f);
    beacon_mgr_init();
    bk_state_init();
}

void bearing_update(const float gyro[3]) {
    ab_vel_tick();  /* 1kHz 丢帧计数 */

    const cam_v_ground_t *va = perception_v_ground(IMGB_CH_A);
    bool has_v = va->valid;

    s_has_v = 0;
    if (has_v) {
        s_has_v   = 1;
        s_vc_fwd  = va->vc_fwd;
        s_vc_left = va->vc_left;

        /* CTU光流: 角度补偿 → ray2_to_ground 投影 → 帧间差分 → BW2 */
        if (perception_frame_age(IMGB_CH_A) == 0) {
            float dt = (float)perception_frame_interval_ch(IMGB_CH_A) * 0.001f;
            float h  = gcs_param[PID_TARGET_HEIGHT];

            /* 1. CTU 角度补偿 */
            float crx_c, cry_c;
            flow_vel_correct(va->crx, va->cry, gyro, dt, &crx_c, &cry_c);

            /* 2. 补偿后 ray → ground (倾斜相机几何正确) */
            float gc[2];
            ray2_to_ground(gc, perception_get_L(IMGB_CH_A),
                           perception_get_p_lvl(IMGB_CH_A), crx_c, cry_c, h);

            /* 3. 帧间差分 + BW2 */
            flow_vel_feed(gc[0], gc[1], dt);
        }

        s_alpha   = atan2f(va->dir_left, va->dir_fwd);

        /* 方向 → 世界 yaw 观测: ψ_drone = ψ_car + V_YAW_OFF − α */
        if ((fabsf(cosf(s_alpha)) > 1e-6f || fabsf(sinf(s_alpha)) > 1e-6f)
            && g_car_theta_valid) {
            s_yaw_obs = wrap_pi(g_car_theta + V_YAW_OFF - s_alpha);
            yaw_est_correct(s_yaw_obs);
        }

        /* 旋转补偿: body ground → world */
        float yaw = attitude_get()->yaw * DEG_TO_RAD_F;
        float vn, vw;
        ground_to_world(&vn, &vw, s_vc_fwd, s_vc_left, yaw);
        s_pos_n = -vn;
        s_pos_w = -vw;
    }

    /* α-β: 只在有新数据时更新, 保证滤波器采样率 = 实际帧率 */
    ab_vel_update(s_vc_fwd, s_vc_left);

    /* circles → tracker */
    float dn = s_pos_n, dw_west = s_pos_w;
    float yaw = attitude_get()->yaw * DEG_TO_RAD_F;
    vec2f_t wc[TRACKER_MAX_POINTS * 2];
    uint8   total = 0;
    uint8   ch_max = 1;
#ifndef SINGLE_CAM
    ch_max = 2;
#endif
    for (uint8 ch = 0; ch < ch_max; ch++) {
        vec2f_t gc[TRACKER_MAX_POINTS];
        uint8 n = perception_circles_ground(ch, gc, TRACKER_MAX_POINTS);
        for (uint8 i = 0; i < n && total < sizeof(wc)/sizeof(wc[0]); i++) {
            float wn, ww;
            ground_to_world(&wn, &ww, gc[i].x, gc[i].y, yaw);
            wc[total].x = dn  + wn;
            wc[total].y = dw_west + ww;
            total++;
        }
    }
    tracker_update(wc, total);
    s_circles_fed = total;

    /* ── 灯塔匹配 + 状态更新 (1kHz, V丢失时跳过).
     *   丢视觉时不动 g_bk: stamp 冻结 → 窗口不变 → 车继续跑 ── */
    if (s_has_v) {
        vec2f_t all_circles[TRACKER_MAX_POINTS * 2];
        uint8   ac_n = 0;
        for (uint8 ch = 0; ch < ch_max && ac_n < sizeof(all_circles)/sizeof(all_circles[0]); ch++) {
            uint8 n = perception_circles_ground(ch, all_circles + ac_n, TRACKER_MAX_POINTS);
            ac_n += n;
        }
        beacon_mgr_update(all_circles, ac_n,
                          s_vc_fwd, s_vc_left,
                          g_car_n_cm, g_car_w_cm,
                          attitude_get()->yaw * DEG_TO_RAD_F,
                          perception_get_R_c2b(IMGB_CH_A),
                          perception_get_L(IMGB_CH_A),
                          perception_get_p_lvl(IMGB_CH_A),
                          gcs_param[PID_TARGET_HEIGHT]);

        /* 填入 g_bk (cm→m) */
        const beacon_slot_t *slots = beacon_mgr_slots();
        g_bk.beacon_count = BEACON_COUNT;
        for (uint8 i = 0; i < BEACON_COUNT; i++) {
            g_bk.beacons[i].world_n   = slots[i].world.x * 0.01f;
            g_bk.beacons[i].world_w   = slots[i].world.y * 0.01f;
            g_bk.beacons[i].state     = (slots[i].state == BK_LIT) ? BK_ST_LIT : BK_ST_UNVISITED;
            g_bk.beacons[i].in_view   = slots[i].matched;
            g_bk.beacons[i].explored  = slots[i].explored;
            g_bk.beacons[i].visible   = slots[i].visible;
            g_bk.beacons[i].body_dist = slots[i].world_dist * 0.01f;
            g_bk.beacons[i].matched_n = slots[i].matched_nw[0] * 0.01f;
            g_bk.beacons[i].matched_w = slots[i].matched_nw[1] * 0.01f;
            g_bk.beacons[i].slot_id   = i;
            /* hidden 已废弃: 过点判断移至飞机端, visited_last 管理 */
            g_bk.beacons[i].hidden = false;
        }

        g_bk.stamp++;
    }
    /* 丢视觉时不动 g_bk: stamp 冻结 → 窗口不变 → 车继续跑 */
}

float  bearing_pos_pitch(void) { return s_vc_fwd; }
float  bearing_pos_roll(void)  { return s_vc_left; }
float  bearing_dir_pitch(void) { return cosf(s_alpha); }
float  bearing_dir_roll(void)  { return sinf(s_alpha); }
float  bearing_yaw_obs(void)   { return s_yaw_obs; }
float  bearing_alpha(void)     { return s_alpha; }
float  bearing_world_n(void)   { return s_pos_n; }
float  bearing_world_w(void)   { return s_pos_w; }
uint8  bearing_has_v(void)     { return s_has_v; }
uint8  bearing_circles_fed(void) { return s_circles_fed; }
void   bearing_flow_vel(float *vf, float *vl) { flow_vel_get(vf, vl); }
