#ifndef ROTATE_COMP_H
#define ROTATE_COMP_H

#include "attitude.h" // 用于引入 quaternion_t

typedef struct {
    float x;
    float y;
    float z;
} vec3_t;

quaternion_t quat_from_axis_angle(float x, float y, float theta_degrees);
quaternion_t quat_inverse(quaternion_t q);
float get_theta_from_xy(int16_t x, int16_t y);
void transform_and_extract(quaternion_t q, float x, float y, float *out_x, float *out_y);

#endif
