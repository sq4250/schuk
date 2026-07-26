#include "perception.h"
#include "config.h"
#include "app/gcs_comm/gcs_comm.h"
/* bearing.h 不再在此处 include, 由 task_est 做路由 */
#include "core/linalg/linalg.h"
#include "core/image/projection.h"
#include "app/est/attitude/attitude.h"
#include "hal/imgb/hal_imgb.h"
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
    /* ZYZ + 同轴平移: 从 body-frame 出发, 每次基于变换后的轴
     *  Group 1: TransZ(d₁), RotZ(θ₁)       (同轴可交换)
     *  Group 2: TransY(a),  RotY(α)        (同轴可交换, Y'=RotZ(θ₁)·(0,1,0))
     *  Group 3: TransZ(d₂), RotZ(θ₂)       (同轴可交换, Z''=光轴)
     *
     *  R_cam→body = RotZ(θ₁)·RotY(α)·RotZ(θ₂)
     *  p_cam_in_body = (0,0,d₁) + a·Y' + d₂·Z'' */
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
    p[0] = -a*st1 + d2*ox;    /* Y' = (-sinθ₁, cosθ₁, 0), 左方向 */
    p[1] =  a*ct1 + d2*oy;
    p[2] =  d1    + d2*oz;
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
static uint16          s_tick[2], s_interval[2];
static float           s_dbg_px[2], s_dbg_py[2], s_dbg_h;
static volatile uint8  s_dbg_new;

void perception_init(void) {
    precompute_all();
    /* cam1→UART_3 物理接 CH_A, cam2→UART_5 物理接 CH_B */
    imgb_init(IMGB_CH_A, HW_IMGA_UART, HW_IMGA_BAUD, HW_IMGA_TX, HW_IMGA_RX);
#ifndef SINGLE_CAM
    imgb_init(IMGB_CH_B, HW_IMGB_UART, HW_IMGB_BAUD, HW_IMGB_TX, HW_IMGB_RX);
#endif
    imgb_start(IMGB_CH_A);
#ifndef SINGLE_CAM
    imgb_start(IMGB_CH_B);
#endif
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

/* ═══════════════════════════════════════════════════════════════
 *  新 API — 纯几何投影 (供 task_est 使用)
 * ═══════════════════════════════════════════════════════════════ */

/* 图像板轮询 (薄封装, 解除 task_est 对 hal_imgb 的直接依赖) */
bool perception_poll_ch(uint8 ch, vision_pixel_t *raw_out) {
    return imgb_poll(ch, raw_out);
}

/* 一站式投影: 像素 → 机体地面坐标 (cm)
 * 同时更新内部缓存, 使 perception_v_ground() 等旧查询 API 可用. */
perception_frame_t perception_process_frame(const vision_pixel_t *raw,
                                             const float q[4],
                                             float height_cm) {
    perception_frame_t f;
    memset(&f, 0, sizeof(f));

    /* 高度钳位 */
    float h = height_cm;
    if (h < 20.0f) h = 20.0f;
    if (h > 300.0f) h = 300.0f;

    /* 水平化矩阵 */
    quat_t qq = { q[0], q[1], q[2], q[3] };
    float M[9];
    leveling_matrix_from_quat(M, &qq);

    /* L = M · R_c2b */
    float L[9];
    linalg_mat_mul(M, R_c2b[0], L);
    memcpy(s_L[0], L, sizeof(L));

    float p_lvl[3];
    linalg_rot_apply(M, p_cam[0], p_lvl);
    memcpy(s_p_lvl[0], p_lvl, sizeof(p_lvl));

    /* ── V 中心 ── */
    float pcx = raw->v_center_px - CAM_CX;
    float pcy = raw->v_center_py - CAM_CY;
    float crx, cry;
    pixel_to_ray_vec(pcx, pcy, &crx, &cry);
    f.crx = crx;
    f.cry = cry;

    s_v[0].crx = crx;
    s_v[0].cry = cry;
    s_v[0].valid = false;
    s_cir_n[0] = 0;

    if (raw->v_found) {
        float gr[2];
        ray2_to_ground(gr, L, p_lvl, crx, cry, h);
        f.v_found      = true;
        f.v_confidence = raw->v_confidence;
        f.v_fwd_cm     = gr[0];
        f.v_left_cm    = gr[1];

        s_v[0].vc_fwd     = gr[0];
        s_v[0].vc_left    = gr[1];
        s_v[0].confidence = raw->v_confidence;
        s_v[0].valid      = true;

        /* V 方向: 沿 v_dir 偏移 15px → tip ray → ground 差分 */
        s_v[0].dir_fwd = 0.0f; s_v[0].dir_left = 0.0f;
        float vn = sqrtf(raw->v_dir_px * raw->v_dir_px + raw->v_dir_py * raw->v_dir_py);
        if (vn > 1e-6f) {
            float step = 15.0f / vn;
            float trx, try_;
            pixel_to_ray_vec(pcx + step * raw->v_dir_px, pcy + step * raw->v_dir_py, &trx, &try_);
            float gt[2];
            ray2_to_ground(gt, L, p_lvl, trx, try_, h);
            float dx = gt[0] - gr[0], dy = gt[1] - gr[1];   /* gr 即 V 中心地面点, 已算 */
            float dn = sqrtf(dx * dx + dy * dy);
            if (dn > 1e-6f) { dx /= dn; dy /= dn; }
            f.v_dir_fwd  = dx;
            f.v_dir_left = dy;
            s_v[0].dir_fwd = dx;
            s_v[0].dir_left = dy;
        }
    }

    /* ── 圆点 ── */
    uint8 n = raw->circle_count;
    if (n > PERC_MAX_CIRCLES) n = PERC_MAX_CIRCLES;
    for (uint8 i = 0; i < n; i++) {
        float ccx = (float)(raw->circles[i].x - (CAM_IMG_W / 2));
        float ccy = (float)(raw->circles[i].y - (CAM_IMG_H / 2));
        float rx, ry;
        pixel_to_ray_vec(ccx, ccy, &rx, &ry);
        ray2_to_ground(&f.circles[i].x, L, p_lvl, rx, ry, h);
        s_circles[0][i] = f.circles[i];
    }
    f.circle_count = n;
    s_cir_n[0] = n;

    /* 帧计数 */
    s_raw[0] = *raw;
    s_interval[0] = s_tick[0];
    s_tick[0] = 0;
    s_age[0] = 0;

    return f;
}

