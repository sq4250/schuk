#pragma once
#include "zf_common_typedef.h"
#include "hal/imu/hal_imu.h"
#include "pid.h"
#include "filter.h"

typedef struct {
    float rate_kp, rate_ki, rate_kd;
    float angle_kp;
    float angle_ref, angle_fb, rate_ref;
    float gyro_p, gyro_r;     /* deg/s */
    float spd_ref, spd_fb;    /* 速度环 参考/反馈 */
    float out_p, out_r;       /* duty */
    float rate_out;
} bal_dbg_t;

void  bal_init(void);
void  bal_sync_params(void);
void  bal_loop(const imu_data_t *imu);
void  bal_reset(void);
float bal_pitch(void);
float bal_roll(void);
void  bal_set(float pitch_angle, float roll_angle);
void  bal_set_spd(float fwd_spd, float left_spd);  /* 直设速度目标 (阶跃测试) */
void  bal_freeze(void);
void  bal_thaw(void);
void  bal_get_dbg(bal_dbg_t *d);
