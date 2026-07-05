#include "projection.h"
#include <math.h>

/* ================================================================
 *  水平化矩阵: 消 roll/pitch, 保留 yaw
 * ================================================================ */

void leveling_matrix_from_quat(float M[9], const quat_t *q) {
    /* 输入 q = body→world (姿态EKF输出); 取共轭 world→body 后消 roll/pitch
     * M: body→level, level 系 Z∥world_Z, X/Y 保留 body 前向在水平面投影 */
    float w = q->w, x = -q->x, y = -q->y, z = -q->z;
    float A = w * y - z * x;
    float B = w * x + z * y;
    float C = x * x + y * y;
    float denom = w * w + z * z;

    if (denom < 1e-6f) {
        M[0] = 1.0f; M[1] = 0.0f; M[2] = 0.0f;
        M[3] = 0.0f; M[4] = 1.0f; M[5] = 0.0f;
        M[6] = 0.0f; M[7] = 0.0f; M[8] = 1.0f;
        return;
    }
    float inv_d = 1.0f / denom;

    M[0] = 1.0f - 2.0f * A * A * inv_d;
    M[1] = 2.0f * B * A * inv_d;
    M[2] = 2.0f * A;
    M[3] = M[1];
    M[4] = 1.0f - 2.0f * B * B * inv_d;
    M[5] = -2.0f * B;
    M[6] = -2.0f * A;
    M[7] = 2.0f * B;
    M[8] = 1.0f - 2.0f * C;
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
