#include "bearing.h"
#include "config.h"
#include "utils/phys_const.h"
#include "app/gcs_comm/gcs_comm.h"
#include "app/car_comm/car_comm.h"
#include "core/perception/perception.h"
#include "core/attitude/attitude.h"
#include "core/yaw_estimator/yaw_estimator.h"
#include "core/ab_vel/ab_vel.h"
#include "core/flow_vel/flow_vel.h"
#include "core/image/projection.h"
#include "core/beacon_mgr/beacon_mgr.h"
#include <math.h>

/* ═══════════════════════════════════════════════════════════════
 *  bearing — 视觉融合 + α-β 滤波 (内嵌, 100Hz)
 *
 *  perception 投影 → α-β 平滑 → yaw + 信标匹配定位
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
    beacon_mgr_init();
    flow_vel_init(perception_get_R_c2b(IMGB_CH_A), 5.0f);  /* BW2 5Hz 截止 */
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

        /* 方向 → yaw 观测 */
        if (fabsf(cosf(s_alpha)) > 1e-6f || fabsf(sinf(s_alpha)) > 1e-6f) {
            s_yaw_obs = wrap_pi(V_YAW_OFF - s_alpha);
            yaw_est_correct(s_yaw_obs);
        }
    }

    /* α-β: 只在有新数据时更新, 保证滤波器采样率 = 实际帧率 */
    ab_vel_update(s_vc_fwd, s_vc_left);

    /* ══ 信标匹配: 替代 tracker, 用已知信标 world 坐标 + 检测 circle → 飞机位置 ══ */
    float yaw = attitude_get()->yaw * DEG_TO_RAD_F;

    /* 飞机 world 位置初估: car UART 上报 + V中心 body-ground */
    {
        car_state_t car = car_get();
        float car_vn, car_vw;
        ground_to_world(&car_vn, &car_vw, s_vc_fwd, s_vc_left, yaw);
        s_pos_n = car.world_x - car_vn;
        s_pos_w = car.world_y - car_vw;
    }

    /* 收集所有 circle body-ground 坐标, 喂入信标匹配器 */
    {
        uint8   total = 0;
        uint8   ch_max = 1;
        vec2f_t circles[TRACKER_MAX_POINTS * 2];
    #ifndef SINGLE_CAM
        ch_max = 2;
    #endif
        for (uint8 ch = 0; ch < ch_max; ch++) {
            vec2f_t gc[TRACKER_MAX_POINTS];
            uint8 n = perception_circles_ground(ch, gc, TRACKER_MAX_POINTS);
            for (uint8 i = 0; i < n && total < sizeof(circles)/sizeof(circles[0]); i++) {
                circles[total] = gc[i];  /* body-ground (fwd,left,cm) */
                total++;
            }
        }
        s_circles_fed = total;
        beacon_mgr_update(circles, total, s_pos_n, s_pos_w, yaw);
    }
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
