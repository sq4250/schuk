#include "perception.h"
#include "config.h"
#include "hal/imgb/hal_imgb.h"
#include "core/linalg/linalg.h"
#include "utils/phys_const.h"
#include "core/world_estimator/world_estimator.h"
#include "core/yaw_estimator/yaw_estimator.h"
#include "core/image/tracker.h"
#include "core/image/projection.h"
#include <math.h>

/* ═══════════════════════════════════════════════════════════════
 *  init 期预计算常量 (安装后不变)
 * ═══════════════════════════════════════════════════════════════ */

static float R_c2b[9];    /* cam→body 旋转 */
static float p_cam[3];    /* cam 在 body 中的位置 (cm) */

static void precompute_camera_constants(void) {
    dh_camera_t cam = {
        .theta1_deg = CAM_A_THETA1_DEG,
        .d1_cm      = CAM_A_D1_CM,
        .alpha_deg  = CAM_A_ALPHA_DEG,
        .a_cm       = CAM_A_A_CM,
        .theta2_deg = CAM_A_THETA2_DEG,
        .d2_cm      = CAM_A_D2_CM,
    };
    float T[16];
    dh_fk_camera(&cam, T);
    dh_extract_Rp(T, R_c2b, p_cam);
}

/* ═══════════════════════════════════════════════════════════════
 *  每帧状态
 * ═══════════════════════════════════════════════════════════════ */

static float s_forward, s_left;   /* V 方向 (ground 系) */
static bool  s_had_v;             /* 上一帧是否有 V */

void perception_init(void) {
    precompute_camera_constants();
    world_est_init();
    yaw_est_init();
    tracker_init();
    s_forward = 0.0f; s_left = 0.0f; s_had_v = false;
}

/* ================================================================
 *  ground 差分: 两个 cam射线 → ground → 差分 → 归一化方向
 * ================================================================ */

static void ground_direction(float out_dir[2],
                             const float L[9], const float p_lvl[3],
                             float c_rx, float c_ry,   /* center ray */
                             float t_rx, float t_ry,   /* tip ray */
                             float h) {
    float gr_c[2], gr_t[2];
    ray2_to_ground(gr_c, L, p_lvl, c_rx, c_ry, h);
    ray2_to_ground(gr_t, L, p_lvl, t_rx, t_ry, h);

    float dx = gr_t[0] - gr_c[0], dy = gr_t[1] - gr_c[1];
    float dn = sqrtf(dx * dx + dy * dy);
    if (dn > 1e-6f) { dx /= dn; dy /= dn; }
    out_dir[0] = dx; out_dir[1] = dy;
}

/* ================================================================
 *  主更新 (1kHz → 每 20ms 实际有数据)
 * ================================================================ */

bool perception_update(const nav_state_t *ns) {
    vision_ray_t vis;

    if (!imgb_poll(IMGB_CH_A, &vis)) {
        if (!s_had_v) tracker_update(0, 0);
        return s_had_v;
    }

    s_had_v = vis.v_found;
    if (!vis.v_found) { tracker_update(0, 0); return false; }

    float h = ns->height;
    if (h < 10.0f) h = 10.0f;

    /* ── 每帧一次 ── */
    float M[9];
    leveling_matrix_from_quat(M, &ns->q);

    float L[9], p_lvl[3];
    {
        /* L = M · R_c2b, p_lvl = M · p_cam */
        float mR[9];
        linalg_mat_mul(M, R_c2b, mR);
        for (int i = 0; i < 9; i++) L[i] = mR[i];
        linalg_rot_apply(M, p_cam, p_lvl);
    }

    /* 1. V 中心 → ground */
    float vc_fwd, vc_left;
    {
        float gr[2];
        ray2_to_ground(gr, L, p_lvl, vis.v_center.x, vis.v_center.y, h);
        vc_fwd = gr[0]; vc_left = gr[1];
    }

    /* 2. V 方向: cam射线对 → ground 差分 */
    s_forward = 0.0f; s_left = 0.0f;
    bool has_dir = false;
    {
        float dc = vis.v_tip.x - vis.v_center.x;
        float dr = vis.v_tip.y - vis.v_center.y;
        if (fabsf(dc) > 1e-6f || fabsf(dr) > 1e-6f) {
            float dir[2];
            ground_direction(dir, L, p_lvl,
                             vis.v_center.x, vis.v_center.y,
                             vis.v_tip.x,    vis.v_tip.y, h);
            s_forward = dir[0]; s_left = dir[1]; has_dir = true;
        }
    }

    /* 3. V 方向 → 航向修正 */
    if (has_dir) {
        yaw_est_correct(-atan2f(s_left, s_forward)
                        + V_YAW_OFFSET_DEG * (PI_F / 180.0f));
    }

    /* 4. V 中心 → world → 飞机位置 */
    float vc_north, vc_west;
    ground_to_world(&vc_north, &vc_west, vc_fwd, vc_left, yaw_est_get());

    const drone_world_state_t *car = world_est_get_car();
    float drone_north = (car ? car->north : 0.0f) - vc_north;
    float drone_west  = (car ? car->west  : 0.0f) - vc_west;
    world_est_set_position(drone_north, drone_west);

    /* 5. 圆形目标 → ground → world → tracker */
    {
        uint8 n = vis.circle_count;
        if (n > TRACKER_MAX_POINTS) n = TRACKER_MAX_POINTS;
        vec2f_t det[TRACKER_MAX_POINTS];
        for (uint8 i = 0; i < n; i++) {
            float gr[2], cn, cw;
            ray2_to_ground(gr, L, p_lvl,
                           vis.circles[i].x, vis.circles[i].y, h);
            ground_to_world(&cn, &cw, gr[0], gr[1], yaw_est_get());
            det[i].x = drone_north + cn;
            det[i].y = drone_west  + cw;
        }
        tracker_update(det, n);
    }

    return true;
}
