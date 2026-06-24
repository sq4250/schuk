#include "perception.h"
#include "mid/ipc.h"
#include "core/world_estimator/world_estimator.h"
#include "core/yaw_estimator/yaw_estimator.h"
#include "core/image/tracker.h"
#include "core/image/projection.h"
#include <math.h>

/* ── 内部状态 ── */

static VisionShare vis;
static uint32 vis_last_ts;
static float lv_dx, lv_dy;

void perception_init(void) {
    vision_share_init();
    world_est_init();
    yaw_est_init();
    tracker_init();
    vis_last_ts = 0;
}

/* ================================================================
 *  perception_update — 50Hz
 * ================================================================ */
bool perception_update(const nav_state_t *ns) {

    bool vis_new = vision_share_read(&vis, &vis_last_ts);
    bool v_found = vis.v_found;

    float h = ns->height;
    if (h < 10.0f) h = 10.0f;

    if (!v_found) {
        tracker_update(0, 0);
        return false;
    }

    float px = (float)vis.v_center_pixel_x - CAM_CX;
    float py = (float)vis.v_center_pixel_y - CAM_CY;

    if (!vis_new) return true;

    /* ── fresh frame ── */

    float M[9];
    leveling_matrix_from_quat(M, &ns->q);

    /* 1. V-center: pixel → leveled */
    float lv_c[2];
    pixel_to_ground(lv_c, px, py, M, h);

    /* 2. V-direction: pixel → leveled */
    lv_dx = 0.0f; lv_dy = 0.0f;
    bool has_dir = false;
    {
        float vn = sqrtf(vis.v_dir_pixel_x * vis.v_dir_pixel_x + vis.v_dir_pixel_y * vis.v_dir_pixel_y);
        if (vn > 1e-6f) {
            float step = (float)V_DIR_PX_STEP / vn;
            float lv_t[2];
            pixel_to_ground(lv_t, px + step * vis.v_dir_pixel_x, py + step * vis.v_dir_pixel_y, M, h);
            float dx = lv_t[0] - lv_c[0];
            float dy = lv_t[1] - lv_c[1];
            float dn = sqrtf(dx * dx + dy * dy);
            if (dn > 1e-6f) {
                lv_dx = dx / dn;
                lv_dy = dy / dn;
                has_dir = true;
            }
        }
    }

    /* car state */
    const drone_world_state_t *car_w = world_est_get_car();

    /* 3. yaw correction: V-direction → drone world yaw */
    if (has_dir) {
        yaw_est_correct(-atan2f(lv_dy, lv_dx));
    }

    /* 4. V-center: ground → world → world_est */
    float world_dx, world_dy;
    ground_to_world(&world_dx, &world_dy, lv_c[0], lv_c[1], yaw_est_get());
    float drone_world_x = (car_w ? car_w->world_x : 0.0f) - world_dx;
    float drone_world_y = (car_w ? car_w->world_y : 0.0f) - world_dy;
    world_est_set_position(drone_world_x, drone_world_y);

    /* 5. circles → tracker */
    {
        uint8 n = vis.circle_count;
        if (n > TRACKER_MAX_POINTS) n = TRACKER_MAX_POINTS;
        vec2f_t det[TRACKER_MAX_POINTS];
        for (uint8 i = 0; i < n; i++) {
            float cx = (float)vis.circles[i].pixel_x - CAM_CX;
            float cy = (float)vis.circles[i].pixel_y - CAM_CY;
            float lv_r[2], wx, wy;
            pixel_to_ground(lv_r, cx, cy, M, h);
            ground_to_world(&wx, &wy, lv_r[0], lv_r[1], yaw_est_get());
            det[i].x = drone_world_x + wx;
            det[i].y = drone_world_y + wy;
        }
        tracker_update(det, n);
    }

    return true;
}

