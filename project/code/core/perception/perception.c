#include "perception.h"
#include "config.h"
#include "mid/ipc.h"
#include "core/world_estimator/world_estimator.h"
#include "core/yaw_estimator/yaw_estimator.h"
#include "core/image/tracker.h"
#include "core/image/projection.h"
#include <math.h>

static vision_share_t vis;
static uint32 vis_last_ts;
static float v_forward, v_left;   /* V 方向在 ground 系 */

void perception_init(void) {
    vision_share_init();
    world_est_init();
    yaw_est_init();
    tracker_init();
    vis_last_ts = 0;
}

bool perception_update(const nav_state_t *ns) {
    if (!vision_share_poll(&vis_last_ts)) {
        if (!vis.v_found) tracker_update(0, 0);
        return vis.v_found;
    }

    vision_share_copy(&vis);

    if (!vis.v_found) { tracker_update(0, 0); return false; }

    float h = ns->height;
    if (h < 10.0f) h = 10.0f;

    float px = (float)vis.v_center_pixel_x - CAM_CX;
    float py = (float)vis.v_center_pixel_y - CAM_CY;

    float M[9];
    leveling_matrix_from_quat(M, &ns->q);

    /* 1. V 中心: pixel → ground(前,左) */
    float vc_fwd, vc_left;
    {
        float gr[2];
        pixel_to_ground(gr, px, py, M, h);
        vc_fwd = gr[0];  vc_left = gr[1];
    }

    /* 2. V 方向: pixel → ground 方向向量 */
    v_forward = 0.0f; v_left = 0.0f;
    bool has_dir = false;
    {
        float vn = sqrtf(vis.v_dir_pixel_x * vis.v_dir_pixel_x
                       + vis.v_dir_pixel_y * vis.v_dir_pixel_y);
        if (vn > 1e-6f) {
            float step = (float)V_DIR_PX_STEP / vn;
            float gr_tip[2];
            pixel_to_ground(gr_tip,
                px + step * vis.v_dir_pixel_x,
                py + step * vis.v_dir_pixel_y, M, h);
            float d_fwd = gr_tip[0] - vc_fwd;
            float d_left = gr_tip[1] - vc_left;
            float dn = sqrtf(d_fwd * d_fwd + d_left * d_left);
            if (dn > 1e-6f) {
                v_forward = d_fwd / dn;
                v_left    = d_left / dn;
                has_dir = true;
            }
        }
    }

    /* 3. V 方向 → 航向观测 */
    if (has_dir) yaw_est_correct(-atan2f(v_left, v_forward));

    /* 4. V 中心: ground(前,左) → world(北,西) → 飞机位置 */
    float vc_north, vc_west;
    ground_to_world(&vc_north, &vc_west, vc_fwd, vc_left, yaw_est_get());

    const drone_world_state_t *car = world_est_get_car();
    float drone_north = (car ? car->world_x : 0.0f) - vc_north;
    float drone_west  = (car ? car->world_y : 0.0f) - vc_west;
    world_est_set_position(drone_north, drone_west);

    /* 5. 圆形目标 → ground → world → tracker */
    {
        uint8 n = vis.circle_count;
        if (n > TRACKER_MAX_POINTS) n = TRACKER_MAX_POINTS;
        vec2f_t det[TRACKER_MAX_POINTS];
        for (uint8 i = 0; i < n; i++) {
            float cx = (float)vis.circles[i].pixel_x - CAM_CX;
            float cy = (float)vis.circles[i].pixel_y - CAM_CY;
            float gr[2], c_north, c_west;
            pixel_to_ground(gr, cx, cy, M, h);
            ground_to_world(&c_north, &c_west, gr[0], gr[1], yaw_est_get());
            det[i].x = drone_north + c_north;
            det[i].y = drone_west  + c_west;
        }
        tracker_update(det, n);
    }

    return true;
}
