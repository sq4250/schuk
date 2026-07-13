#include "perception.h"
#include "config.h"
#include "app/gcs_comm/gcs_comm.h"
#include "app/bearing/bearing.h"
#include "core/linalg/linalg.h"
#include "core/image/projection.h"
#include "core/attitude/attitude.h"
#include "hal/ipc_vision/ipc_vision.h"
#include <math.h>
#include <stdio.h>

/* ═══════════════════════════════════════════════════════════════
 *  init 期预计算常量 (安装后不变)
 * ═══════════════════════════════════════════════════════════════ */

static float R_c2b[2][9];    /* [ch][9] */
static float p_cam[2][3];    /* [ch][3] */
static float s_L[2][9];      /* [ch][9] L = M·R_c2b 缓存 */
static float s_p_lvl[2][3];  /* [ch][3] p_lvl = M·p_cam 缓存 */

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
    precompute_one(CAM_A_THETA1_DEG, CAM_A_D1_CM, CAM_A_ALPHA_DEG,
                   CAM_A_A_CM, CAM_A_THETA2_DEG, CAM_A_D2_CM, R_c2b[0], p_cam[0]);
#ifndef SINGLE_CAM
    precompute_one(CAM_B_THETA1_DEG, CAM_B_D1_CM, CAM_B_ALPHA_DEG,
                   CAM_B_A_CM, CAM_B_THETA2_DEG, CAM_B_D2_CM, R_c2b[1], p_cam[1]);
#endif
}

void perception_sync(void) { precompute_all(); }

/* ═══════════════════════════════════════════════════════════════
 *  每帧状态 (ground 系结果, 相对飞机投影)
 * ═══════════════════════════════════════════════════════════════ */

static cam_v_ground_t  s_v[2];      /* 两路 V ground */
static vision_pixel_t  s_raw[2];    /* 最后接收的原始像素数据 */
static vec2f_t         s_circles[2][TRACKER_MAX_POINTS];
static uint8           s_cir_n[2];
static uint16          s_age[2];    /* 距上次新数据的 ticks, 超时失效 */
static bool            s_new;       /* 本帧有新的 IPC 数据 */
static uint16          s_tick[2], s_interval[2];
static float           s_dbg_px[2], s_dbg_py[2], s_dbg_h;
static volatile uint8  s_dbg_new;

/* 调试打印: 始终保留最后一次 V 检测值, 没看到就冻结 */
static vision_pixel_t  s_last_v[2];

void perception_init(void) {
    vision_share_init();
    precompute_all();
}

/* ================================================================
 *  单路相机 → ground 投影 (像素→ray→ground)
 * ================================================================ */

static void project_one_ch(uint8 ch, const vision_pixel_t *vis,
                           const float M[9], float h) {
    s_v[ch].valid = false;
    s_cir_n[ch] = 0;

    /* L = M · R_c2b */
    float L[9];
    linalg_mat_mul(M, R_c2b[ch], L);
    memcpy(s_L[ch], L, sizeof(L));

    float p_lvl[3];
    linalg_rot_apply(M, p_cam[ch], p_lvl);
    memcpy(s_p_lvl[ch], p_lvl, sizeof(p_lvl));

    /* 像素中心 → ray */
    float pcx = vis->v_center_px - CAM_CX;
    float pcy = vis->v_center_py - CAM_CY;
    float crx, cry;
    pixel_to_ray_vec(pcx, pcy, &crx, &cry);
    s_v[ch].crx = crx;
    s_v[ch].cry = cry;

    /* V 中心 */
    if (vis->v_found) {
        float gr[2];
        ray2_to_ground(gr, L, p_lvl, crx, cry, h);
        s_v[ch].vc_fwd     = gr[0];
        s_v[ch].vc_left    = gr[1];
        s_v[ch].confidence = vis->v_confidence;
        s_v[ch].valid      = true;

        /* V 方向: 沿 v_dir 偏移 15px → tip ray → ground 差分 */
        s_v[ch].dir_fwd = 0.0f; s_v[ch].dir_left = 0.0f;
        float vn = sqrtf(vis->v_dir_px * vis->v_dir_px + vis->v_dir_py * vis->v_dir_py);
        if (vn > 1e-6f) {
            float step = 15.0f / vn;
            float trx, try_;
            pixel_to_ray_vec(pcx + step * vis->v_dir_px, pcy + step * vis->v_dir_py, &trx, &try_);
            float gc[2], gt[2];
            ray2_to_ground(gc, L, p_lvl, crx, cry, h);
            ray2_to_ground(gt, L, p_lvl, trx, try_, h);
            float dx = gt[0] - gc[0], dy = gt[1] - gc[1];
            float dn = sqrtf(dx * dx + dy * dy);
            if (dn > 1e-6f) { dx /= dn; dy /= dn; }
            s_v[ch].dir_fwd = dx; s_v[ch].dir_left = dy;
        }
    }

    /* circles: 像素 → ray → ground */
    uint8 n = vis->circle_count;
    if (n > TRACKER_MAX_POINTS) n = TRACKER_MAX_POINTS;
    for (uint8 i = 0; i < n; i++) {
        float ccx = (float)(vis->circles[i].x - (CAM_IMG_W / 2));
        float ccy = (float)(vis->circles[i].y - (CAM_IMG_H / 2));
        float rx, ry;
        pixel_to_ray_vec(ccx, ccy, &rx, &ry);
        ray2_to_ground(&s_circles[ch][i].x, L, p_lvl, rx, ry, h);
    }
    s_cir_n[ch] = n;
}

/* ================================================================
 *  主更新
 * ================================================================ */

static uint32 s_vision_ts;  /* 去重用 */
static uint16 s_vision_tick; /* 帧间隔计数 */

void perception_update(const float q[4], float height) {
    s_new = false;
    s_vision_tick++;
    vision_pixel_t ra = {0}, rb = {0};
    bool ha = false, hb = false;

    vision_share_t vs;
    if (vision_share_read(&vs, &s_vision_ts)) {
        s_new = true;
        s_vision_tick = 0;
        ha = true;
        ra.v_found      = vs.v_found;
        ra.v_confidence = 1.0f;  /* 共享内存不带置信度, 默认 1 */
        ra.v_center_px  = vs.v_center_px;
        ra.v_center_py  = vs.v_center_py;
        ra.v_dir_px     = vs.v_dir_px;
        ra.v_dir_py     = vs.v_dir_py;
        ra.circle_count = vs.circle_count;
        uint16 nc = ra.circle_count;
        if (nc > IMG_MAX_CIRCLES) nc = IMG_MAX_CIRCLES;
        for (uint16 i = 0; i < nc; i++) {
            ra.circles[i].x = vs.circles[i].x;
            ra.circles[i].y = vs.circles[i].y;
        }
    }

    float h = height;
    if (h < 20.0f) h = 20.0f;
    if (h > 300.0f) h = 300.0f;   /* 调试期钳位, 无TOF时防漂移 */

    quat_t qq = {q[0], q[1], q[2], q[3]};
    float M[9];
    leveling_matrix_from_quat(M, &qq);

    attitude_t *att = attitude_get();

    if (ha) {
        s_interval[0] = s_tick[0]; s_tick[0] = 0; s_age[0] = 0; s_raw[0] = ra;
        project_one_ch(0, &ra, M, h);
        if (ra.v_found) { s_last_v[0] = ra; }
    }
    else    { s_tick[0]++; if (++s_age[0] > 200) { s_v[0].valid = false; s_cir_n[0] = 0; } }

#ifndef SINGLE_CAM
    if (hb) {
        s_interval[1] = s_tick[1]; s_tick[1] = 0; s_age[1] = 0; s_raw[1] = rb;
        project_one_ch(1, &rb, M, h);
        if (rb.v_found) { s_last_v[1] = rb; }
    }
    else    { s_tick[1]++; if (++s_age[1] > 200) { s_v[1].valid = false; s_cir_n[1] = 0; } }
#endif

    if (ha) {
        s_dbg_px[0] = s_raw[0].v_center_px; s_dbg_py[0] = s_raw[0].v_center_py;
        s_dbg_h = h; s_dbg_new = 1;
    }
    if (hb) {
        s_dbg_px[1] = s_raw[1].v_center_px; s_dbg_py[1] = s_raw[1].v_center_py;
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

const float *perception_get_R_c2b(uint8 ch) { return R_c2b[ch]; }
const float *perception_get_L(uint8 ch)     { return s_L[ch]; }
const float *perception_get_p_lvl(uint8 ch) { return s_p_lvl[ch]; }
const vision_pixel_t *perception_raw_pixel(uint8 ch) { return &s_raw[ch]; }

uint8 perception_dbg_poll(float *ax, float *ay, float *bx, float *by, float *h) {
    if (!s_dbg_new) return 0;
    *ax = s_dbg_px[0]; *ay = s_dbg_py[0];
    *bx = s_dbg_px[1]; *by = s_dbg_py[1];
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
uint8 perception_frame_age(uint8 ch) { return (uint8)s_age[ch]; }

uint16 perception_frame_interval_ch(uint8 ch) {
    return (ch < 2) ? s_interval[ch] : 0;
}

/* 调试打印: task 层周期调用, 始终打印 s_last_v (有就更新, 没有就冻结) */
void perception_print_dbg(void) {
    printf("%.1f,%.1f,%.1f,%.1f,%.1f,%.1f\r\n",
           (double)s_last_v[0].v_center_px, (double)s_last_v[0].v_center_py,
           (double)s_last_v[1].v_center_px, (double)s_last_v[1].v_center_py,
           (double)bearing_world_n(), (double)bearing_world_w());
}
