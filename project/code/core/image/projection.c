#include "projection.h"
#include "config.h"
#include <math.h>

#ifndef M_PI_F
#define M_PI_F 3.14159265358979323846f
#endif

/* ================================================================
 *  像素 → cam系视线向量 (鱼眼模型)
 *
 *  r = √(px² + py²), θ = k·r
 *  ray = (sinθ·(-py/r), sinθ·(px/r), cosθ)
 *
 *  cam系约定: +Z = 光轴指向场景, rz = cosθ > 0
 *  传输只传 (rx, ry), 接收端重建 rz = +√(1-rx²-ry²)
 * ================================================================ */

void pixel_to_ray_vec(float px, float py, float *rx, float *ry) {
    float r = sqrtf(px * px + py * py);
    if (r < 1e-6f) {
        *rx = 0.0f; *ry = 0.0f; return;
    }
    float rad     = CAM_K_DEG_PER_PIX * r * (M_PI_F / 180.0f);
    float sin_ang = sinf(rad);
    float inv_r   = 1.0f / r;
    *rx =  sin_ang * py * inv_r;   /* 图像上→cam+X */
    *ry = -sin_ang * px * inv_r;   /* 图像右→cam+Y */
}

/* ================================================================
 *  水平化矩阵: 消 roll/pitch, 保留 yaw
 * ================================================================ */

void leveling_matrix_from_quat(float M[9], const quat_t *q) {
    /* q = body→world (NWU), M: body→level
     * level 系: Z = world_Z, X = body前向在水平面的投影, Y = Z×X
     * 几何: M = R_level→world^T · R_body→world */
    float w = q->w, x = q->x, y = q->y, z = q->z;

    /* R_body→world (NWU standard) */
    float R00 = 1.0f - 2.0f*(y*y + z*z);
    float R01 = 2.0f*(x*y - w*z);
    float R02 = 2.0f*(x*z + w*y);
    float R10 = 2.0f*(x*y + w*z);
    float R11 = 1.0f - 2.0f*(x*x + z*z);
    float R12 = 2.0f*(y*z - w*x);
    float R20 = 2.0f*(x*z - w*y);
    float R21 = 2.0f*(y*z + w*x);
    float R22 = 1.0f - 2.0f*(x*x + y*y);

    /* body前向水平投影归一化 → level X */
    float fx = R00, fy = R10;
    float fn = sqrtf(fx*fx + fy*fy);
    if (fn < 1e-6f) { fx = 1.0f; fy = 0.0f; }
    else            { fx /= fn; fy /= fn; }

    /* M = [lx, ly, 0; -ly, lx, 0; 0, 0, 1] · R_body→world  (列主序) */
    float lx = fx, ly = fy;
    M[0] = lx*R00 + ly*R10;   M[3] = lx*R01 + ly*R11;   M[6] = lx*R02 + ly*R12;
    M[1] =-ly*R00 + lx*R10;   M[4] =-ly*R01 + lx*R11;   M[7] =-ly*R02 + lx*R12;
    M[2] = R20;                M[5] = R21;                M[8] = R22;
}

/* ================================================================
 *  3×3 列主序 MV: out = M · v
 * ================================================================ */

static void mat3_mv(const float M[9], const float v[3], float out[3]) {
    for (int i = 0; i < 3; i++) {
        out[i] = M[i] * v[0] + M[3+i] * v[1] + M[6+i] * v[2];
    }
}

/* ================================================================
 *  cam系视线 → ground
 *
 *  L = M · R_c2b        (相机→水平旋转, 每帧1次)
 *  p_lvl = M · p_cam    (相机在水平系中的位置, cm)
 *
 *  射线: P(t) = p_lvl + t · (L · r_cam),  t ≥ 0
 *  地面: Z = -h_cm
 *
 *  t = (-h_cm - p_lvl.z) / r_lvl.z
 *  g_xy = p_lvl.xy + t · r_lvl.xy
 *
 *  cam +Z = 光轴指向场景, r_cam.z > 0 始终
 * ================================================================ */

void ray_to_ground(float out_cm[2],
                   const float L[9], const float p_lvl[3],
                   float rx, float ry, float rz, float h_cm) {
    float r_cam[3] = { rx, ry, rz };
    float r_lvl[3];
    mat3_mv(L, r_cam, r_lvl);

    float t = (-h_cm - p_lvl[2]) / (r_lvl[2] + 1e-6f);
    out_cm[0] = p_lvl[0] + t * r_lvl[0];   /* forward, cm */
    out_cm[1] = p_lvl[1] + t * r_lvl[1];   /* left,    cm */
}

void ray2_to_ground(float out_cm[2],
                    const float L[9], const float p_lvl[3],
                    float rx, float ry, float h_cm) {
    float r2 = rx * rx + ry * ry;
    float rz = (r2 < 1.0f) ? sqrtf(1.0f - r2) : 0.0f;
    ray_to_ground(out_cm, L, p_lvl, rx, ry, rz, h_cm);
}

/* ================================================================
 *  ground(前,左) → world NWU(北,西)
 * ================================================================ */

void ground_to_world(float *north_cm, float *west_cm,
                     float forward_cm, float left_cm, float yaw_rad) {
    float c = cosf(yaw_rad), s = sinf(yaw_rad);
    *north_cm = forward_cm * c - left_cm * s;
    *west_cm  = forward_cm * s + left_cm * c;
}

/* ================================================================
 *  world NWU(北,西) → ground(前,左)
 * ================================================================ */

void world_to_ground(float *forward_cm, float *left_cm,
                     float north_cm, float west_cm, float yaw_rad) {
    float c = cosf(yaw_rad), s = sinf(yaw_rad);
    *forward_cm =  north_cm * c + west_cm * s;
    *left_cm    = -north_cm * s + west_cm * c;
}
