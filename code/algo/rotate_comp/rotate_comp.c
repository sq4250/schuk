#include "rotate_comp.h"
#include "attitude.h"
#include "phys_const.h"
#include <math.h>
#include <stdint.h>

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

static vec3_t quat_rotate_vec(quaternion_t q, vec3_t v) {
    quaternion_t v_quat = {0, v.x, v.y, v.z};
    quaternion_t q_inv = quat_inverse(q);
    quaternion_t rotated = quat_multiply(quat_multiply(q, v_quat), q_inv);
    vec3_t result = {rotated.q1, rotated.q2, rotated.q3};
    return result;
}

quaternion_t quat_from_axis_angle(float x, float y, float theta_degrees) {
    float theta_rad = theta_degrees * PI_F / 180.0f;
    float half_theta = theta_rad / 2.0f;

    float axis_len = sqrtf(x * x + y * y);
    if (axis_len == 0.0f) {
        quaternion_t identity = {1, 0, 0, 0};
        return identity;
    }

    float nx = -y / axis_len;
    float ny = x / axis_len;

    quaternion_t q;
    q.q0 = cosf(half_theta);
    q.q1 = nx * sinf(half_theta);
    q.q2 = ny * sinf(half_theta);
    q.q3 = 0.0f;

    return quat_normalize(q);
}


quaternion_t quat_inverse(quaternion_t q) {
    float n_sq = q.q0 * q.q0 + q.q1 * q.q1 + q.q2 * q.q2 + q.q3 * q.q3;
    if (n_sq == 0.0f) {
        quaternion_t identity = {1, 0, 0, 0};
        return identity;
    }
    quaternion_t result = {q.q0 / n_sq, -q.q1 / n_sq, -q.q2 / n_sq, -q.q3 / n_sq};
    return result;
}

float get_theta_from_xy(int16_t x, int16_t y) {
    float length = sqrtf((float)x * x + (float)y * y);
    float theta = 0.7933f * length;
    if (theta > 60.0f) theta = 60.0f;
    if (theta < -60.0f) theta = -60.0f;
    return theta;
}


void transform_and_extract(quaternion_t q, float x, float y, float *out_x, float *out_y) {
    float theta = get_theta_from_xy((int16_t)x, (int16_t)y);
    quaternion_t q_xy = quat_from_axis_angle(x, -y, theta);
    quaternion_t q_inv = quat_inverse(q);
    quaternion_t combined = quat_multiply(q_xy, q_inv);

    vec3_t v = {0, 0, 1};
    vec3_t result = quat_rotate_vec(combined, v);

    *out_x = result.x;
    *out_y = -result.y;
}