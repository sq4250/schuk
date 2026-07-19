/**
 * beacon_fov_check.c — FOV多边形 (world NWU, cm)
 *
 * body 4角→ground → RotZ(yaw)+car_world → world 四边形
 * world_poly[i] = car_world + RotZ(yaw)×(body_poly[i] − V_body)
 */
#include "beacon_fov_check.h"
#include "config.h"
#include "core/image/projection.h"
#include <math.h>

static float s_ray[4][2];   /* 4角 cam系 ray */
static float s_poly[4][2];   /* world NWU (cm) */
static bool  s_valid;

void fov_init(void) {
    float px[4] = {-CAM_CX,  CAM_CX,  CAM_CX, -CAM_CX};
    float py[4] = {-CAM_CY, -CAM_CY,  CAM_CY,  CAM_CY};
    for (int i = 0; i < 4; i++)
        pixel_to_ray_vec(px[i], py[i], &s_ray[i][0], &s_ray[i][1]);
}

void fov_update(const float R_c2b[9], const float L[9], const float p_lvl[3],
                float h_cm, float v_fwd, float v_left,
                float car_n, float car_w, float yaw) {
    if (h_cm < 20.0f) h_cm = 20.0f;
    float c = cosf(yaw), s = sinf(yaw);

    for (int i = 0; i < 4; i++) {
        float gr[2];
        ray2_to_ground(gr, L, p_lvl, s_ray[i][0], s_ray[i][1], h_cm);
        /* body→world: 以car为基准 */
        float dx = gr[0] - v_fwd;   /* body相对V */
        float dy = gr[1] - v_left;
        s_poly[i][0] = car_n + (dx * c - dy * s);   /* world NWU cm */
        s_poly[i][1] = car_w + (dx * s + dy * c);
    }
    s_valid = true;
}

bool fov_contains(float wn, float ww) {
    if (!s_valid) return false;
    int cross = 0;
    for (int i = 0; i < 4; i++) {
        int j = (i + 1) & 3;
        float yi = s_poly[i][1], yj = s_poly[j][1];
        if ((yi > ww) == (yj > ww)) continue;
        float xi = s_poly[i][0] + (ww - yi) * (s_poly[j][0] - s_poly[i][0]) / (yj - yi);
        if (xi > wn) cross ^= 1;
    }
    return cross != 0;
}
