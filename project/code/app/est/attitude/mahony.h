#pragma once
#include "zf_common_typedef.h"

typedef struct {
    float q[4];         /* 四元数 body→world (全3D旋转) */
    float bias[3];      /* 陀螺零偏 deg/s */
    float bias_int[3];  /* Mahony 积分项 (仅 roll/pitch 轴) */
    float roll_rad, pitch_rad;  /* rad, yaw 由 attitude 统一管理 */
    float a_ext[2];     /* 估计外部加速度 m/s² */
    uint8  ok;
} mahony_t;

#ifdef __cplusplus
extern "C" {
#endif

void  mahony_init(mahony_t *f, float kp, float ki);
void  mahony_update(mahony_t *f, float gx, float gy, float gz,
                    float ax, float ay, float az, float dt);

#ifdef __cplusplus
}
#endif
