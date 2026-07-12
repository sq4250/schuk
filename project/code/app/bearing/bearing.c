#include "bearing.h"
#include "config.h"
#include "utils/phys_const.h"
#include "hal/imgb/hal_imgb.h"
#include "core/perception/perception.h"
#include "core/attitude/attitude.h"
#include "core/yaw_estimator/yaw_estimator.h"
#include "core/image/projection.h"
#include "core/image/tracker.h"
#include <math.h>

/* ═══════════════════════════════════════════════════════════════
 *  bearing — 视觉融合模块
 *
 *  输入: perception (V + circles ground 系) + attitude (yaw)
 *  输出: V中心位置 + yaw_est 修正 + tracker 目标点
 * ═══════════════════════════════════════════════════════════════ */

#define OFFSET_ALPHA 0.01f    /* offset 标定 EMA 系数 */

static float wrap_pi(float a) {
    while (a >  PI_F) a -= 2.0f * PI_F;
    while (a < -PI_F) a += 2.0f * PI_F;
    return a;
}

static const float V_YAW_OFF = V_YAW_OFFSET_DEG * (PI_F / 180.0f);

/* offset: A−B, 位置, 在线标定统一到 A 系 */
static float s_offset_fwd, s_offset_left;
static bool  s_offset_ok;    /* 至少一次双路同框才有效 */

/* 本帧输出 */
static float s_yaw_obs, s_alpha, s_vc_fwd, s_vc_left, s_pos_n, s_pos_w;
static uint8 s_has_v;

void bearing_init(void) {
    s_offset_fwd  = 0.0f;
    s_offset_left = 0.0f;
    s_offset_ok   = false;
    yaw_est_init();
    tracker_init();
}

void bearing_update(void) {
    /* ── 双 V 融合 ── */
    const cam_v_ground_t *va = perception_v_ground(IMGB_CH_A);
    const cam_v_ground_t *vb = perception_v_ground(IMGB_CH_B);
    bool ha = va->valid, hb = vb->valid;

    float vc_fwd = 0, vc_left = 0;
    float alpha = 0.0f;
    bool  has_v = false;

    if (ha && hb) {
        /* 双路同框: A 直出, 同时标定 offset = A−B */
        s_offset_fwd  += (va->vc_fwd - vb->vc_fwd - s_offset_fwd)  * OFFSET_ALPHA;
        s_offset_left += (va->vc_left - vb->vc_left - s_offset_left) * OFFSET_ALPHA;
        s_offset_ok = true;
        vc_fwd  = va->vc_fwd;
        vc_left = va->vc_left;
        float df = 0.5f * (va->dir_fwd + vb->dir_fwd);
        float dl = 0.5f * (va->dir_left + vb->dir_left);
        alpha = atan2f(dl, df);
        has_v = true;

    } else if (ha) {
        /* 仅 A: 直出 */
        vc_fwd = va->vc_fwd; vc_left = va->vc_left;
        alpha  = atan2f(va->dir_left, va->dir_fwd);
        has_v = true;

    } else if (hb && s_offset_ok) {
        /* 仅 B: B + offset → A 系 */
        vc_fwd = vb->vc_fwd + s_offset_fwd;
        vc_left = vb->vc_left + s_offset_left;
        alpha  = atan2f(vb->dir_left, vb->dir_fwd);
        has_v = true;
    }

    float yaw = attitude_get()->yaw * DEG_TO_RAD_F;

    s_has_v = 0;
    if (has_v) {
        s_has_v = 1;
        s_vc_fwd = vc_fwd; s_vc_left = vc_left;
        s_alpha  = alpha;

        /* ── 航向观测 ── */
        if (fabsf(cosf(alpha)) > 1e-6f || fabsf(sinf(alpha)) > 1e-6f) {
            s_yaw_obs = wrap_pi(V_YAW_OFF - alpha);
            yaw_est_correct(s_yaw_obs);
        }
        /* ── 位置观测 ── */
        float vn, vw;
        ground_to_world(&vn, &vw, vc_fwd, vc_left, yaw);
        s_pos_n = -vn;
        s_pos_w = -vw;
    }

    /* ── 目标点: 双路 circles → world → tracker ── */
    float dn = s_pos_n, dw_west = s_pos_w;
    vec2f_t wc[TRACKER_MAX_POINTS * 2];
    uint8   total = 0;
    for (uint8 ch = 0; ch < 2; ch++) {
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
}

/* ── 直接观测值 getter ── */
float bearing_pos_pitch(void) { return s_vc_fwd; }
float bearing_pos_roll(void)  { return s_vc_left; }
float bearing_dir_pitch(void) { return cosf(s_alpha); }
float bearing_dir_roll(void)  { return sinf(s_alpha); }
float bearing_yaw_obs(void) { return s_yaw_obs; }
float bearing_alpha(void)   { return s_alpha; }
float bearing_world_n(void) { return s_pos_n; }
float bearing_world_w(void) { return s_pos_w; }
uint8  bearing_has_v(void)      { return s_has_v; }

