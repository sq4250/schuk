#include "perception.h"
#include "config.h"
#include "core/linalg/linalg.h"
#include "core/image/projection.h"
#include <math.h>

/* ═══════════════════════════════════════════════════════════════
 *  init 期预计算常量 (安装后不变)
 * ═══════════════════════════════════════════════════════════════ */

static float R_c2b[2][9];    /* [ch][9] */
static float p_cam[2][3];    /* [ch][3] */

static void precompute_one(float th1, float d1, float al, float aa,
                           float th2, float d2, float R[9], float p[3]) {
    dh_camera_t cam = {th1, d1, al, aa, th2, d2};
    float T[16];
    dh_fk_camera(&cam, T);
    dh_extract_Rp(T, R, p);
}

static void precompute_all(void) {
    precompute_one(CAM_A_THETA1_DEG, CAM_A_D1_CM, CAM_A_ALPHA_DEG,
                   CAM_A_A_CM, CAM_A_THETA2_DEG, CAM_A_D2_CM, R_c2b[0], p_cam[0]);
    precompute_one(CAM_B_THETA1_DEG, CAM_B_D1_CM, CAM_B_ALPHA_DEG,
                   CAM_B_A_CM, CAM_B_THETA2_DEG, CAM_B_D2_CM, R_c2b[1], p_cam[1]);
}

/* ═══════════════════════════════════════════════════════════════
 *  每帧状态 (ground 系结果, 相对飞机投影)
 * ═══════════════════════════════════════════════════════════════ */

static cam_v_ground_t  s_v[2];      /* 两路 V ground */
static vec2f_t         s_circles[2][TRACKER_MAX_POINTS];
static uint8           s_cir_n[2];

void perception_init(void) {
    precompute_all();
}

/* ================================================================
 *  ground 差分求方向
 * ================================================================ */

static void ground_direction(float out_dir[2],
                             const float L[9], const float p_lvl[3],
                             float crx, float cry, float trx, float try_, float h) {
    float gc[2], gt[2];
    ray2_to_ground(gc, L, p_lvl, crx, cry,  h);
    ray2_to_ground(gt, L, p_lvl, trx, try_, h);
    float dx = gt[0] - gc[0], dy = gt[1] - gc[1];
    float dn = sqrtf(dx * dx + dy * dy);
    if (dn > 1e-6f) { dx /= dn; dy /= dn; }
    out_dir[0] = dx; out_dir[1] = dy;
}

/* ================================================================
 *  单路相机 → ground 投影
 * ================================================================ */

static void project_one_ch(uint8 ch, const vision_ray_t *vis,
                           const float M[9], float h) {
    s_v[ch].valid = false;
    s_cir_n[ch] = 0;

    /* L = M · R_c2b */
    float L[9], mR[9];
    linalg_mat_mul(M, R_c2b[ch], mR);
    for (int i = 0; i < 9; i++) L[i] = mR[i];

    float p_lvl[3];
    linalg_rot_apply(M, p_cam[ch], p_lvl);

    /* V 中心 */
    if (vis->v_found) {
        float gr[2];
        ray2_to_ground(gr, L, p_lvl, vis->v_center.x, vis->v_center.y, h);
        s_v[ch].vc_fwd     = gr[0];
        s_v[ch].vc_left    = gr[1];
        s_v[ch].confidence = vis->v_confidence;
        s_v[ch].valid      = true;

        /* V 方向 */
        s_v[ch].dir_fwd = 0.0f; s_v[ch].dir_left = 0.0f;
        float dc = vis->v_tip.x - vis->v_center.x;
        float dr = vis->v_tip.y - vis->v_center.y;
        if (fabsf(dc) > 1e-6f || fabsf(dr) > 1e-6f) {
            float tmp[2];
            ground_direction(tmp, L, p_lvl,
                             vis->v_center.x, vis->v_center.y,
                             vis->v_tip.x,    vis->v_tip.y, h);
            s_v[ch].dir_fwd = tmp[0]; s_v[ch].dir_left = tmp[1];
        }
    }

    /* circles */
    uint8 n = vis->circle_count;
    if (n > TRACKER_MAX_POINTS) n = TRACKER_MAX_POINTS;
    for (uint8 i = 0; i < n; i++) {
        ray2_to_ground(&s_circles[ch][i].x, L, p_lvl,
                       vis->circles[i].x, vis->circles[i].y, h);
    }
    s_cir_n[ch] = n;
}

/* ================================================================
 *  主更新
 * ================================================================ */

void perception_update(const float q[4], float height) {
    vision_ray_t ra, rb;
    bool ha = imgb_poll(IMGB_CH_A, &ra);
    bool hb = imgb_poll(IMGB_CH_B, &rb);

    float h = height;
    if (h < 10.0f) h = 10.0f;

    quat_t qq = {q[0], q[1], q[2], q[3]};
    float M[9];
    leveling_matrix_from_quat(M, &qq);

    if (ha) { project_one_ch(0, &ra, M, h); }
    else    { s_v[0].valid = false; s_cir_n[0] = 0; }

    if (hb) { project_one_ch(1, &rb, M, h); }
    else    { s_v[1].valid = false; s_cir_n[1] = 0; }
}

/* ================================================================
 *  查询 API
 * ================================================================ */

const cam_v_ground_t *perception_v_ground(uint8 ch) { return &s_v[ch]; }

uint8 perception_circles_ground(uint8 ch, vec2f_t *out, uint8 max_n) {
    uint8 n = s_cir_n[ch];
    if (n > max_n) n = max_n;
    for (uint8 i = 0; i < n; i++) out[i] = s_circles[ch][i];
    return n;
}
