#include "bearing.h"
#include "config.h"
#include "utils/phys_const.h"
#include "hal/imgb/hal_imgb.h"
#include "app/car_comm/car_comm.h"
#include "core/perception/perception.h"
#include "core/yaw_estimator/yaw_estimator.h"
#include "core/world_estimator/world_estimator.h"
#include "core/image/projection.h"
#include "core/image/tracker.h"
#include <math.h>

/* ═══════════════════════════════════════════════════════════════
 *  bearing — 视觉融合模块
 *
 *  输入: car_comm (小车世界位姿) + perception (V + circles ground 系)
 *  输出: yaw_est (航向修正) + world_est (飞机/小车位置) + tracker (目标点)
 *
 *  航向观测:
 *    α = atan2(dir_left, dir_fwd)      V 在 ground 系中的角度
 *    ψ_drone = ψ_car + V_YAW_OFF − α
 *
 *  位置观测:
 *    drone_world = car.world − ground_to_world(V_center, yaw)
 *
 *  目标点:
 *    circles → ground_to_world → tracker
 * ═══════════════════════════════════════════════════════════════ */

static float wrap_pi(float a) {
    while (a >  PI_F) a -= 2.0f * PI_F;
    while (a < -PI_F) a += 2.0f * PI_F;
    return a;
}

static const float V_YAW_OFF = V_YAW_OFFSET_DEG * (PI_F / 180.0f);

/* offset 标定: A - B, 在线估计, 统一输出到 A 系 */
#define OFFSET_ALPHA 0.01f
static float s_offset_fwd, s_offset_left;

/* 本帧直接观测值 */
static float s_yaw_obs, s_alpha, s_dir_fwd, s_dir_left, s_vc_fwd, s_vc_left, s_pos_n, s_pos_w;
static float s_world_a_n, s_world_a_w, s_world_b_n, s_world_b_w;
static float s_gnd_a_fwd, s_gnd_a_left, s_gnd_b_fwd, s_gnd_b_left;
static uint8 s_has_v;

void bearing_init(void) {
    yaw_est_init();
    world_est_init();
    tracker_init();
}

void bearing_update(void) {
    car_state_t car = car_get();
    /* car 初始化为原点 (无车机回传时以此运行) */
    world_est_set_car(car.pos_x, car.pos_y, car.ax, car.ay);

    /* ── 双 V 融合 ── */
    const cam_v_ground_t *va = perception_v_ground(IMGB_CH_A);
    const cam_v_ground_t *vb = perception_v_ground(IMGB_CH_B);
    bool ha = va->valid, hb = vb->valid;

    float vc_fwd = 0, vc_left = 0, dir_fwd = 0, dir_left = 0;
    bool  has_v = false;
    float pos_R = 100.0f;

    if (ha && hb) {
        /* 在线标定 offset = A - B, 统一到 A 系 */
        s_offset_fwd  += (va->vc_fwd - vb->vc_fwd - s_offset_fwd)  * OFFSET_ALPHA;
        s_offset_left += (va->vc_left - vb->vc_left - s_offset_left) * OFFSET_ALPHA;
        /* B 对齐到 A 系 */
        float b_fwd  = vb->vc_fwd  + s_offset_fwd;
        float b_left = vb->vc_left + s_offset_left;
        vc_fwd  = 0.5f * (va->vc_fwd  + b_fwd);
        vc_left = 0.5f * (va->vc_left + b_left);
        dir_fwd  = 0.5f * (va->dir_fwd  + vb->dir_fwd);
        dir_left = 0.5f * (va->dir_left + vb->dir_left);
        pos_R = WORLD_EST_R_DUAL;
        has_v = true;
    } else if (ha) {
        vc_fwd  = va->vc_fwd;  vc_left = va->vc_left;
        dir_fwd  = va->dir_fwd; dir_left = va->dir_left;
        pos_R = WORLD_EST_R_SINGLE;
        has_v = true;
    } else if (hb) {
        /* B 拉到 A 系 */
        vc_fwd  = vb->vc_fwd  + s_offset_fwd;
        vc_left = vb->vc_left + s_offset_left;
        dir_fwd  = vb->dir_fwd; dir_left = vb->dir_left;
        pos_R = WORLD_EST_R_SINGLE;
        has_v = true;
    }

    float yaw = yaw_est_get();  /* 本帧航向, 位置观测和 circles 共用 */

    s_has_v = 0;
    if (has_v) {
        s_has_v = 1;
        s_vc_fwd = vc_fwd; s_vc_left = vc_left;
        s_dir_fwd = dir_fwd; s_dir_left = dir_left;

        /* ── 航向观测 ── */
        s_alpha = atan2f(dir_left, dir_fwd);
        if (fabsf(dir_fwd) > 1e-6f || fabsf(dir_left) > 1e-6f) {
            s_yaw_obs = wrap_pi(car.yaw + V_YAW_OFF - s_alpha);
            yaw_est_correct(s_yaw_obs);
        }

        /* ── 位置观测 ── */
        float vn, vw;
        ground_to_world(&vn, &vw, vc_fwd, vc_left, yaw);
        s_pos_n = car.pos_x - vn;
        s_pos_w = car.pos_y - vw;
        world_est_update_position(s_pos_n, s_pos_w, pos_R);

        /* ── 各路世界坐标缓存 ── */
        if (ha) {
            s_gnd_a_fwd = va->vc_fwd; s_gnd_a_left = va->vc_left;
            float an, aw;
            ground_to_world(&an, &aw, va->vc_fwd, va->vc_left, yaw);
            s_world_a_n = car.pos_x - an; s_world_a_w = car.pos_y - aw;
        }
        if (hb) {
            s_gnd_b_fwd = vb->vc_fwd; s_gnd_b_left = vb->vc_left;
            float bn, bw;
            ground_to_world(&bn, &bw, vb->vc_fwd, vb->vc_left, yaw);
            s_world_b_n = car.pos_x - bn; s_world_b_w = car.pos_y - bw;
        }
    }

    /* ── 目标点: 双路 circles → world → tracker ──
     * 有V时用当帧直接测量(无KF延迟), 无V时用KF滤波位置兜底 */
    float dn, dw_west;
    if (has_v) {
        dn = s_pos_n;        /* 直接测量: car − V_world, 当帧 */
        dw_west = s_pos_w;
    } else {
        const drone_world_state_t *dw = world_est_get();
        dn = dw->world_n; dw_west = dw->world_w;
    }
    vec2f_t wc[TRACKER_MAX_POINTS * 2];
    uint8   total = 0;
    for (uint8 ch = 0; ch < 2; ch++) {
        vec2f_t gc[TRACKER_MAX_POINTS];
        uint8 n = perception_circles_ground(ch, gc, TRACKER_MAX_POINTS);
        for (uint8 i = 0; i < n && total < sizeof(wc)/sizeof(wc[0]); i++) {
            float wn, ww;
            ground_to_world(&wn, &ww, gc[i].x, gc[i].y, yaw);
            wc[total].x = dn  + wn;    /* world = drone + offset */
            wc[total].y = dw_west + ww;
            total++;
        }
    }
    tracker_update(wc, total);
}

/* ── 直接观测值 getter ── */
float bearing_vc_fwd(void)     { return s_vc_fwd; }  /* cm */
float bearing_vc_left(void)    { return s_vc_left; } /* cm */
float bearing_yaw_obs(void)    { return s_yaw_obs; }  /* rad */
float bearing_v_alpha(void)    { return s_alpha; }    /* rad */
float bearing_v_dir_fwd(void)  { return s_dir_fwd; }
float bearing_v_dir_left(void) { return s_dir_left; }
float bearing_pos_n(void)       { return s_pos_n; }
float bearing_pos_w(void)       { return s_pos_w; }
uint8  bearing_has_v(void)      { return s_has_v; }
float  bearing_world_a_n(void)  { return s_world_a_n; }
float  bearing_world_a_w(void)  { return s_world_a_w; }
float  bearing_world_b_n(void)  { return s_world_b_n; }
float  bearing_world_b_w(void)  { return s_world_b_w; }
float  bearing_gnd_a_fwd(void)  { return s_gnd_a_fwd; }
float  bearing_gnd_a_left(void) { return s_gnd_a_left; }
float  bearing_gnd_b_fwd(void)  { return s_gnd_b_fwd; }
float  bearing_gnd_b_left(void) { return s_gnd_b_left; }

