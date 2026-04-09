#include "rotate_comp.h"
#include "attitude.h"
#include "phys_const.h"
#include "marker_detection.h"
#include "common.h"
#include "system_log.h"
#include <math.h>

rotate_comp_t rotate_comp;

static float quat_norm(quaternion_t q);
static quaternion_t quat_normalize(quaternion_t q);
static quaternion_t quat_multiply(quaternion_t a, quaternion_t b);
static quaternion_t quat_inverse(quaternion_t q);
static vec3_f_t quat_rotate_vec(quaternion_t q, vec3_f_t v);
static quaternion_t quat_from_axis_angle(int16_t x, int16_t y, float theta_degrees);
static float get_theta_from_xy(int16_t x, int16_t y);
static void transform_and_extract(quaternion_t q, int16_t x, int16_t y, float *out_x, float *out_y);

static float quat_norm(quaternion_t q) {
    return sqrtf(q.q0 * q.q0 + q.q1 * q.q1 + q.q2 * q.q2 + q.q3 * q.q3);
}

static quaternion_t quat_normalize(quaternion_t q) {
    float n = quat_norm(q);
    if (n == 0.0f) {
        quaternion_t zero = {1, 0, 0, 0};
        return zero;
    }
    quaternion_t result = {q.q0 / n, q.q1 / n, q.q2 / n, q.q3 / n};
    return result;
}

static quaternion_t quat_multiply(quaternion_t a, quaternion_t b) {
    quaternion_t result;
    result.q0 = a.q0 * b.q0 - a.q1 * b.q1 - a.q2 * b.q2 - a.q3 * b.q3;
    result.q1 = a.q0 * b.q1 + a.q1 * b.q0 + a.q2 * b.q3 - a.q3 * b.q2;
    result.q2 = a.q0 * b.q2 - a.q1 * b.q3 + a.q2 * b.q0 + a.q3 * b.q1;
    result.q3 = a.q0 * b.q3 + a.q1 * b.q2 - a.q2 * b.q1 + a.q3 * b.q0;
    return result;
}

static vec3_f_t quat_rotate_vec(quaternion_t q, vec3_f_t v) {
    quaternion_t v_quat = {0, v.x, v.y, v.z};
    quaternion_t q_inv = quat_inverse(q);
    quaternion_t rotated = quat_multiply(quat_multiply(q, v_quat), q_inv);
    vec3_f_t result = {rotated.q1, rotated.q2, rotated.q3};
    return result;
}

static quaternion_t quat_from_axis_angle(int16_t x, int16_t y, float theta_degrees) {
    float theta_rad = theta_degrees * PI_F / 180.0f;
    float half_theta = theta_rad / 2.0f;

    float axis_len = sqrtf((float)x * x + (float)y * y);
    if (axis_len == 0.0f) {
        quaternion_t identity = {1, 0, 0, 0};
        return identity;
    }

    float nx = (float)-y / axis_len;
    float ny = (float) x / axis_len;

    quaternion_t q;
    q.q0 = cosf(half_theta);
    q.q1 = nx * sinf(half_theta);
    q.q2 = ny * sinf(half_theta);
    q.q3 = 0.0f;

    return quat_normalize(q);
}


static quaternion_t quat_inverse(quaternion_t q) {
    float n_sq = q.q0 * q.q0 + q.q1 * q.q1 + q.q2 * q.q2 + q.q3 * q.q3;
    if (n_sq == 0.0f) {
        quaternion_t identity = {1, 0, 0, 0};
        return identity;
    }
    quaternion_t result = {q.q0 / n_sq, -q.q1 / n_sq, -q.q2 / n_sq, -q.q3 / n_sq};
    return result;
}

static float get_theta_from_xy(int16_t x, int16_t y) {
    float length = sqrtf((float)x * x + (float)y * y);
    float theta = 0.7933f * length;
    if (theta >  60.0f) theta =  60.0f;
    if (theta < -60.0f) theta = -60.0f;
    return theta;
}


static void transform_and_extract(quaternion_t q, int16_t x, int16_t y, float *out_x, float *out_y) {
    float theta = get_theta_from_xy(x, y);
    quaternion_t q_xy = quat_from_axis_angle(-y, -x, theta);
    quaternion_t q_inv = quat_inverse(q);
    quaternion_t combined = quat_multiply(q_xy, q_inv);

    vec3_f_t v = {0, 0, 1};
    vec3_f_t result = quat_rotate_vec(combined, v);

    float inv_z = 1.0f / (fabsf(result.z) + 1e-6f);
    *out_x = -result.y * inv_z;
    *out_y = -result.x * inv_z;
}

void target_point_update(void) {
    if (!shared_target_point_read(&rotate_comp.target_point) || !rotate_comp.target_point.valid) {
        // 目标丢失时保持上一帧位置，速度强制为 0，避免使用陈旧速度值
        rotate_comp.comp_vel.x = 0.0f;
        rotate_comp.comp_vel.y = 0.0f;
        return;
    }

    quaternion_t quat = *attitude_get_quaternion();
    // 先应用中值滤波消图像跳变
    rotate_comp.target_point.x = (int16_t)filter_median_calc(&rotate_comp.median_x, (float)rotate_comp.target_point.x);
    rotate_comp.target_point.y = (int16_t)filter_median_calc(&rotate_comp.median_y, (float)rotate_comp.target_point.y);
    
    // 补偿
    transform_and_extract(quat, rotate_comp.target_point.x, rotate_comp.target_point.y, &rotate_comp.comp_point.x, &rotate_comp.comp_point.y);

    // 巴特沃斯滤波消除高频噪声
    rotate_comp.comp_point.x = filter_bw2_calc(&rotate_comp.bw2_x, rotate_comp.comp_point.x);
    rotate_comp.comp_point.y = filter_bw2_calc(&rotate_comp.bw2_y, rotate_comp.comp_point.y);

    // Alpha-Beta 滤波器平滑输出并估计速度
    rotate_comp.comp_point.x = filter_ab_calc(&rotate_comp.ab_x, rotate_comp.comp_point.x);
    rotate_comp.comp_point.y = filter_ab_calc(&rotate_comp.ab_y, rotate_comp.comp_point.y);

    rotate_comp.comp_vel.x = filter_ab_get_vel(&rotate_comp.ab_x);
    rotate_comp.comp_vel.y = filter_ab_get_vel(&rotate_comp.ab_y);

    // 二阶巴特沃斯滤波器平滑速度
    // rotate_comp.comp_vel.x = filter_bw2_calc(&rotate_comp.bw2_vel_x, rotate_comp.comp_vel.x);
    // rotate_comp.comp_vel.y = filter_bw2_calc(&rotate_comp.bw2_vel_y, rotate_comp.comp_vel.y);

    // if (rotate_comp.dt > 0.0f) {
    //     rotate_comp.comp_vel.x = (rotate_comp.comp_point.x - rotate_comp.lst_comp_point.x) / rotate_comp.dt;
    //     rotate_comp.comp_vel.y = (rotate_comp.comp_point.y - rotate_comp.lst_comp_point.y) / rotate_comp.dt;
    // } else {
    //     rotate_comp.comp_vel.x = 0.0f;
    //     rotate_comp.comp_vel.y = 0.0f;
    // }

    rotate_comp.lst_comp_point = rotate_comp.comp_point;
}

void rotate_comp_init(float sample_freq_hz, float cutoff_freq_hz, float dt_s) {
    filter_bw2_init(&rotate_comp.bw2_x, 50, 5);
    filter_bw2_init(&rotate_comp.bw2_y, 50, 5);

    filter_ab_init(&rotate_comp.ab_x, 0.7, 0.1, 0.015f);
    filter_ab_init(&rotate_comp.ab_y, 0.7, 0.1, 0.015f);

    filter_median_init(&rotate_comp.median_x, 3);
    filter_median_init(&rotate_comp.median_y, 3);

    filter_bw2_init(&rotate_comp.bw2_vel_x, 50, 5);
    filter_bw2_init(&rotate_comp.bw2_vel_y, 50, 5);

    rotate_comp.dt = dt_s;
}

float rotate_comp_get_x(void) {
    return rotate_comp.comp_point.x;
}

float rotate_comp_get_y(void) {
    return rotate_comp.comp_point.y;
}

float rotate_comp_get_vx(void) {
    return rotate_comp.comp_vel.x;
}

float rotate_comp_get_vy(void) {
    return rotate_comp.comp_vel.y;
}
