#include "perception.h"
#include "config.h"
#include "app/gcs_comm/gcs_comm.h"
#include "core/linalg/linalg.h"
#include "core/image/projection.h"
#include <math.h>

/* ═══════════════════════════════════════════════════════════════
 *  init 期预计算常量 (安装后不变)
 * ═══════════════════════════════════════════════════════════════ */

static float R_c2b[2][9];    /* [ch][9] */
static float p_cam[2][3];    /* [ch][3] */

static void precompute_one(float th1_deg, float d1, float al_deg, float a,
                           float th2_deg, float d2, float R_c2b[9], float p[3]) {
    /* DH: R_cam→body = RotZ(θ₁)·RotY(α)·RotZ(θ₂)  (直接就是cam→body!)
     * 光轴方向 = R_cam→body·(0,0,1) = RotZ(θ₁)·RotY(α)第三列  (in body)
     * p_cam_in_body = (a·cosθ₁, a·sinθ₁, d₁) + d₂·光轴方向 */
    float t1 = th1_deg * DEG_TO_RAD_F, al = al_deg * DEG_TO_RAD_F, t2 = th2_deg * DEG_TO_RAD_F;
    float ct1 = cosf(t1), st1 = sinf(t1);
    float ca  = cosf(al),  sa  = sinf(al);
    float ct2 = cosf(t2), st2 = sinf(t2);

    /* A = RotY(α)·RotZ(θ₂) */
    float a00 = ca*ct2, a01 = -ca*st2, a02 = sa;
    float a10 = st2,    a11 = ct2,     a12 = 0.0f;
    float a20 = -sa*ct2, a21 = sa*st2, a22 = ca;

    /* R_c2b = RotZ(θ₁)·A (列主序: col_major[col*3+row]) */
    R_c2b[0] = ct1*a00 - st1*a10;  R_c2b[3] = ct1*a01 - st1*a11;  R_c2b[6] = ct1*a02 - st1*a12;
    R_c2b[1] = st1*a00 + ct1*a10;  R_c2b[4] = st1*a01 + ct1*a11;  R_c2b[7] = st1*a02 + ct1*a12;
    R_c2b[2] = a20;                 R_c2b[5] = a21;                 R_c2b[8] = a22;

    /* 光轴方向 in body + cam 位置 */
    float ox = ct1*sa, oy = st1*sa, oz = ca;
    p[0] = a*ct1 + d2*ox;
    p[1] = a*st1 + d2*oy;
    p[2] = d1    + d2*oz;
}

static void precompute_all(void) {
    float alpha_a = gcs_param[PID_CAM_A_ALPHA];
    float alpha_b = gcs_param[PID_CAM_B_ALPHA];
    precompute_one(CAM_A_THETA1_DEG, CAM_A_D1_CM, alpha_a,
                   CAM_A_A_CM, CAM_A_THETA2_DEG, CAM_A_D2_CM, R_c2b[0], p_cam[0]);
    precompute_one(CAM_B_THETA1_DEG, CAM_B_D1_CM, alpha_b,
                   CAM_B_A_CM, CAM_B_THETA2_DEG, CAM_B_D2_CM, R_c2b[1], p_cam[1]);
}

void perception_sync(void) { precompute_all(); }

/* ═══════════════════════════════════════════════════════════════
 *  每帧状态 (ground 系结果, 相对飞机投影)
 * ═══════════════════════════════════════════════════════════════ */

static cam_v_ground_t  s_v[2];      /* 两路 V ground */
static vision_ray_t    s_raw[2];    /* 最后接收的原始视线数据 */
static vec2f_t         s_circles[2][TRACKER_MAX_POINTS];
static uint8           s_cir_n[2];
static uint16          s_age[2];    /* 距上次新数据的 ticks, 超时失效 */
static uint16          s_tick[2], s_interval[2];
static float           s_dbg_rx[2], s_dbg_ry[2], s_dbg_h;
static volatile uint8  s_dbg_new;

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
    float L[9];
    linalg_mat_mul(M, R_c2b[ch], L);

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
    if (h < 20.0f) h = 20.0f;
    if (h > 300.0f) h = 300.0f;   /* 调试期钳位, 无TOF时防漂移 */

    quat_t qq = {q[0], q[1], q[2], q[3]};
    float M[9];
    leveling_matrix_from_quat(M, &qq);

    if (ha) {
        s_interval[0] = s_tick[0]; s_tick[0] = 0; s_age[0] = 0; s_raw[0] = ra;
        project_one_ch(0, &ra, M, h);
    }
    else    { s_tick[0]++; if (++s_age[0] > 200) { s_v[0].valid = false; s_cir_n[0] = 0; } }

    if (hb) {
        s_interval[1] = s_tick[1]; s_tick[1] = 0; s_age[1] = 0; s_raw[1] = rb;
        project_one_ch(1, &rb, M, h);
    }
    else    { s_tick[1]++; if (++s_age[1] > 200) { s_v[1].valid = false; s_cir_n[1] = 0; } }

    if (ha) {
        s_dbg_rx[0] = s_raw[0].v_center.x; s_dbg_ry[0] = s_raw[0].v_center.y;
        s_dbg_h = h; s_dbg_new = 1;
    }
    if (hb) {
        s_dbg_rx[1] = s_raw[1].v_center.x; s_dbg_ry[1] = s_raw[1].v_center.y;
        s_dbg_h = h; s_dbg_new = 1;
    }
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

const vision_ray_t *perception_raw_ray(uint8 ch) { return &s_raw[ch]; }

uint8 perception_dbg_poll(float *ax, float *ay, float *bx, float *by, float *h) {
    if (!s_dbg_new) return 0;
    *ax = s_dbg_rx[0]; *ay = s_dbg_ry[0];
    *bx = s_dbg_rx[1]; *by = s_dbg_ry[1];
    *h  = s_dbg_h;
    s_dbg_new = 0;
    return 1;
}

uint16 perception_frame_interval(void) {
    uint16 a = s_interval[0], b = s_interval[1];
    if (a == 0) return b;
    if (b == 0) return a;
    return a < b ? a : b;
}
uint16 perception_frame_interval_ch(uint8 ch) {
    return (ch < 2) ? s_interval[ch] : 0;
}
