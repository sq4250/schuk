#include "projection.h"
#include "core/linalg/linalg.h"
#include "utils/phys_const.h"
#include "config.h"
#include <math.h>

/* ================================================================
 *  坐标系约定 (全项目统一 NWU)
 *
 *  图像:   pixel_x 列(→), pixel_y 行(↓)
 *  机体:   X 前, Y 左, Z 上
 *  ground: X 前(forward), Y 左(left), cm
 *  世界:   X 北(north), Y 西(west), cm
 *
 *  相机理想安装: 镜头沿 -Z 俯拍, 图像上=机体前(+X), 图像右=机体左(+Y)
 *  实际安装角在 config.h 中 CAM_MOUNT_PITCH/ROLL/YAW_DEG 可调
 * ================================================================ */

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

void pixel_to_ground(float out_cm[2], const float M[9], float px, float py, float h) {
    /* 图像→相机理想系: 右=左(+Y), 上=前(+X) */
    float img_right =  px;
    float img_up    = -py;

    float r = sqrtf(img_right * img_right + img_up * img_up);

    float rx_cam, ry_cam, rz_cam;
    if (r < 1e-6f) {
        rx_cam = 0.0f; ry_cam = 0.0f; rz_cam = 1.0f;
    } else {
        float rad     = CAM_K_DEG_PER_PIX * r * DEG_TO_RAD_F;
        float sin_ang = sinf(rad);
        float inv_r   = 1.0f / r;
        rx_cam = -sin_ang * img_up    * inv_r;   /* 图像上→前 */
        ry_cam =  sin_ang * img_right * inv_r;   /* 图像右→左 */
        rz_cam = -cosf(rad);                      /* 朝下 */
    }

    /* 相机→机体 (安装角) */
    float Rc[9];
    linalg_rot_from_euler(Rc,
        CAM_MOUNT_ROLL_DEG  * DEG_TO_RAD_F,
        CAM_MOUNT_PITCH_DEG * DEG_TO_RAD_F,
        CAM_MOUNT_YAW_DEG   * DEG_TO_RAD_F);
    float ray_cam[3] = { rx_cam, ry_cam, rz_cam };
    float ray_body[3], ray_lvl[3];
    linalg_rot_apply(Rc, ray_cam, ray_body);
    linalg_rot_apply(M, ray_body, ray_lvl);
    float rx = ray_lvl[0], ry = ray_lvl[1], rz = ray_lvl[2];

    float scale = h / (-rz + 1e-6f);
    out_cm[0] = rx * scale;   /* forward, cm */
    out_cm[1] = ry * scale;   /* left,    cm */
}

void ground_to_world(float *north_cm, float *west_cm,
                     float forward_cm, float left_cm, float yaw_rad) {
    float c = cosf(yaw_rad), s = sinf(yaw_rad);
    *north_cm = forward_cm * c - left_cm * s;
    *west_cm  = forward_cm * s + left_cm * c;
}
