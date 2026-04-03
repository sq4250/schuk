#include "rotate_comp.h"
#include "phys_const.h"

static float rotate_comp_pixel2angel(int16 x, int16 y) {
    return 0.000023 * powf(x, 3) + 0.000000 * powf(x, 2) + 0.704200 * x + -0.000000;
}

void rotate_comp_cal(int16 x, int16 y, float pitch, float roll, float *comp_pitch, float *comp_roll) {
    float raw_angle = rotate_comp_pixel2angel(x, y);
    *comp_pitch = raw_angle * cosf(raw_angle * DEG_TO_RAD_F) - pitch;
    *comp_roll = raw_angle * sinf(raw_angle * DEG_TO_RAD_F) - roll;
}