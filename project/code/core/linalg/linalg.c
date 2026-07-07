#include "linalg.h"
#include "matrix.h"
#include "utils/phys_const.h"
#include <math.h>

void linalg_rot_from_euler(float R[9], float r, float p, float y) {
    float cp = cosf(p), sp = sinf(p);
    float cr = cosf(r), sr = sinf(r);
    float cy = cosf(y), sy = sinf(y);

    R[0] =  cp * cy;  R[1] = sr*sp*cy - cr*sy;  R[2] = cr*sp*cy + sr*sy;
    R[3] =  cp * sy;  R[4] = sr*sp*sy + cr*cy;  R[5] = cr*sp*sy - sr*cy;
    R[6] = -sp;       R[7] = sr * cp;           R[8] = cr * cp;
}

void linalg_rot_apply(const float R[9], const float v[3], float out[3]) {
    /* CMSIS 行主序→我们列主序: R_row=R_col^T, 直接用列主序手动乘 */
    for (int i = 0; i < 3; i++)
        out[i] = R[i]*v[0] + R[3+i]*v[1] + R[6+i]*v[2];
}

void linalg_mat_mul(const float A[9], const float B[9], float C[9]) {
    /* CMSIS 行主序, 我们列主序: C_row = A_row·B_row = A_col^T·B_col^T = (B·A)_col^T
     * 所以传入 (B,A) 才能得到 C = A·B */
    arm_matrix_instance_f32 mA, mB, mC;
    arm_mat_init_f32(&mA, 3, 3, (float *)B);
    arm_mat_init_f32(&mB, 3, 3, (float *)A);
    arm_mat_init_f32(&mC, 3, 3, C);
    arm_mat_mult_f32(&mA, &mB, &mC);
}

void linalg_mat_transpose(const float A[9], float B[9]) {
    arm_matrix_instance_f32 mA, mB;
    arm_mat_init_f32(&mA, 3, 3, (float *)A);
    arm_mat_init_f32(&mB, 3, 3, B);
    arm_mat_trans_f32(&mA, &mB);
}

/* ═══════════════════════════════════════════════════════════════
 *  相机安装 FK (6 参数, 非标准 DH)
 *
 *  光轴方向 = RotZ(θ₁)·RotY(α)·(0,0,1)^T  (in body)
 *  cam位置  = (a, 0, d₁)^T + d₂·光轴方向     (in body)
 *  R_body→cam = RotZ(θ₁)·RotY(α)·RotZ(θ₂)
 *  t = -R_body→cam · cam位置
 *  T_body→cam = [R | t], 列主序 T[col*4+row]
 * ═══════════════════════════════════════════════════════════════ */

void dh_fk_camera(const dh_camera_t *cam, float T_body_to_cam[16]) {
    float t1 = cam->theta1_deg * DEG_TO_RAD_F;
    float al = cam->alpha_deg  * DEG_TO_RAD_F;
    float t2 = cam->theta2_deg * DEG_TO_RAD_F;

    float ct1 = cosf(t1), st1 = sinf(t1);
    float ca  = cosf(al),  sa  = sinf(al);
    float ct2 = cosf(t2), st2 = sinf(t2);

    /* R = RotZ(θ₁) · RotY(α) · RotZ(θ₂), 列主序 */

    /* step 1: R_zy = RotZ(θ₁) · RotY(α) */
    float zy00 = ct1 * ca;
    float zy01 = -st1;
    float zy02 = ct1 * sa;
    float zy10 = st1 * ca;
    float zy11 = ct1;
    float zy12 = st1 * sa;
    float zy20 = -sa;
    float zy21 = 0.0f;
    float zy22 = ca;

    /* step 2: R = R_zy · RotZ(θ₂) */
    float r00 = zy00 * ct2 + zy01 * st2;
    float r01 = -zy00 * st2 + zy01 * ct2;
    float r02 = zy02;
    float r10 = zy10 * ct2 + zy11 * st2;
    float r11 = -zy10 * st2 + zy11 * ct2;
    float r12 = zy12;
    float r20 = zy20 * ct2 + zy21 * st2;
    float r21 = -zy20 * st2 + zy21 * ct2;
    float r22 = zy22;

    /* 光轴方向 in body = R_zy · (0,0,1) = col2 of R_zy */
    float opt_x = zy02, opt_y = zy12, opt_z = zy22;

    /* cam 在 body 位置: 水平距离 a 沿方位角 θ₁ 方向 */
    float cam_x = cam->a_cm * ct1 + cam->d2_cm * opt_x;
    float cam_y = cam->a_cm * st1 + cam->d2_cm * opt_y;
    float cam_z = cam->d1_cm        + cam->d2_cm * opt_z;

    /* t = -R · cam_pos */
    float tx = -(r00 * cam_x + r01 * cam_y + r02 * cam_z);
    float ty = -(r10 * cam_x + r11 * cam_y + r12 * cam_z);
    float tz = -(r20 * cam_x + r21 * cam_y + r22 * cam_z);

    /* 填入 4×4 列主序 */
    T_body_to_cam[ 0] = r00; T_body_to_cam[ 1] = r10; T_body_to_cam[ 2] = r20; T_body_to_cam[ 3] = 0.0f;
    T_body_to_cam[ 4] = r01; T_body_to_cam[ 5] = r11; T_body_to_cam[ 6] = r21; T_body_to_cam[ 7] = 0.0f;
    T_body_to_cam[ 8] = r02; T_body_to_cam[ 9] = r12; T_body_to_cam[10] = r22; T_body_to_cam[11] = 0.0f;
    T_body_to_cam[12] = tx;  T_body_to_cam[13] = ty;  T_body_to_cam[14] = tz;  T_body_to_cam[15] = 1.0f;
}

void dh_extract_Rp(const float T_body_to_cam[16],
                   float R_cam_to_body[9], float p_cam_in_body[3]) {
    /* 从 T_body→cam 提取 R_body→cam (列主序 upper-left 3×3) */
    float R_b2c[9];
    for (int i = 0; i < 9; i++) {
        int col = i / 3, row = i % 3;
        R_b2c[i] = T_body_to_cam[col*4 + row];
    }

    /* 转置得到 R_cam→body = R_body→cam^T */
    linalg_mat_transpose(R_b2c, R_cam_to_body);

    /* p_cam_in_body = -R_cam→body · t */
    float t[3] = { (float)T_body_to_cam[12], (float)T_body_to_cam[13], (float)T_body_to_cam[14] };
    float neg_t[3] = { -t[0], -t[1], -t[2] };
    linalg_rot_apply(R_cam_to_body, neg_t, p_cam_in_body);
}
