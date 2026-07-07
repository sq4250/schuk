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

/* 本帧直接观测值 */
static float s_yaw_obs, s_alpha, s_dir_fwd, s_dir_left, s_vc_fwd, s_vc_left, s_pos_n, s_pos_w;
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

    /* 融合后的 ground 系 V 结果 */
    float vc_fwd = 0, vc_left = 0, dir_fwd = 0, dir_left = 0;
    bool  has_v = false;
    float pos_R = 100.0f;  /* 量测噪声, 融合后可能降低 */

    if (ha && hb) {
        /* 两路都有: ground 系直接判断是否为同一 V
         * (ground 系已统一: 前/左 cm, 相对距离在旋转下不变, 无需 yaw 转 world) */
        float dx = va->vc_fwd - vb->vc_fwd;
        float dy = va->vc_left - vb->vc_left;
        float dist2 = dx*dx + dy*dy;

        if (dist2 < 2500.0f) {  /* 50cm 阈值 → 同一 V, 置信度加权 */
            float ca = va->confidence > 0.1f ? va->confidence : 0.1f;
            float cb = vb->confidence > 0.1f ? vb->confidence : 0.1f;
            float inv = 1.0f / (ca + cb);
            float wa = ca * inv, wb = cb * inv;
            vc_fwd  = wa * va->vc_fwd  + wb * vb->vc_fwd;
            vc_left = wa * va->vc_left + wb * vb->vc_left;
            dir_fwd  = wa * va->dir_fwd  + wb * vb->dir_fwd;
            dir_left = wa * va->dir_left + wb * vb->dir_left;
            /* 融合后等效置信度 → R 反比 */
            float cf = (ca + cb) * 0.5f;
            pos_R = WORLD_EST_R_DUAL / cf;
            has_v = true;
        } else {
            /* 不同位置 → 取置信度高的, 低的当误检 */
            const cam_v_ground_t *pick = va->confidence >= vb->confidence ? va : vb;
            vc_fwd  = pick->vc_fwd;  vc_left = pick->vc_left;
            dir_fwd  = pick->dir_fwd; dir_left = pick->dir_left;
            float cf = pick->confidence > 0.1f ? pick->confidence : 0.1f;
            pos_R = WORLD_EST_R_SINGLE / cf;
            has_v = true;
        }
    } else if (ha) {
        vc_fwd  = va->vc_fwd;  vc_left = va->vc_left;
        dir_fwd  = va->dir_fwd; dir_left = va->dir_left;
        float cf = va->confidence > 0.1f ? va->confidence : 0.1f;
        pos_R = WORLD_EST_R_SINGLE / cf;
        has_v = true;
    } else if (hb) {
        vc_fwd  = vb->vc_fwd;  vc_left = vb->vc_left;
        dir_fwd  = vb->dir_fwd; dir_left = vb->dir_left;
        float cf = vb->confidence > 0.1f ? vb->confidence : 0.1f;
        pos_R = WORLD_EST_R_SINGLE / cf;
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
    }

    /* ── 目标点: 双路 circles → world → tracker ──
     * 有V时用当帧直接测量(无KF延迟), 无V时用KF滤波位置兜底 */
    float dn, dw_west;
    if (has_v) {
        dn = s_pos_n;        /* 直接测量: car − V_world, 当帧 */
        dw_west = s_pos_w;
    } else {
        const drone_world_state_t *dw = world_est_get();
        dn = dw->north; dw_west = dw->west;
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
uint8 bearing_has_v(void)       { return s_has_v; }
