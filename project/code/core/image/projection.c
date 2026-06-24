#include "projection.h"
#include "utils/phys_const.h"
#include "config.h"
#include <math.h>

void leveling_matrix_from_quat(float M[9], const quat_t *q) {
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

void pixel_to_ground(float out[2], const float M[9], float px, float py, float h) {
    float px_body =  px;
    float py_body = -py;

    float r = sqrtf(px_body * px_body + py_body * py_body);

    float ray_x, ray_y, ray_z;
    if (r < 1e-6f) {
        ray_x = 0.0f; ray_y = 0.0f; ray_z = 1.0f;
    } else {
        float rad = CAM_K_DEG_PER_PIX * r * DEG_TO_RAD_F;
        float sin_ang = sinf(rad);
        float inv_r = 1.0f / r;
        ray_x = -sin_ang * py_body * inv_r;
        ray_y =  sin_ang * px_body * inv_r;
        ray_z = -cosf(rad);
    }

    float rx = M[0] * ray_x + M[1] * ray_y + M[2] * ray_z;
    float ry = M[3] * ray_x + M[4] * ray_y + M[5] * ray_z;
    float rz = M[6] * ray_x + M[7] * ray_y + M[8] * ray_z;

    float scale = h / (-rz + 1e-6f);
    out[0] = rx * scale;
    out[1] = ry * scale;
}

void ground_to_world(float *wx, float *wy, float gx, float gy, float yaw) {
    float c = cosf(yaw), s = sinf(yaw);
    *wx = gx * c - gy * s;
    *wy = gx * s + gy * c;
}
