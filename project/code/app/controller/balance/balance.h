#pragma once
#include "zf_common_typedef.h"
#include "hal/imu/hal_imu.h"
#include "core/attitude/attitude.h"
#include "pid.h"
#include "filter.h"

typedef struct {
    float rate_kp, rate_ki, rate_kd;
    float angle_kp;
    float pos_ref, pos_fb;     /* 位置环 参考/反馈 (cm) */
    float spd_ref, spd_fb;     /* 速度环 参考/反馈 (cm/s) */
    float spd_p, spd_i, spd_d; /* 速度环 PID 分量 (cm/s²) */
    float spd_raw;             /* 速度环反馈原始值, LPF前 (cm/s) */
    float angle_ref, angle_fb; /* 角度环 参考/反馈 (°) */
    float rate_ref, gyro_p;    /* 角速度环 参考/反馈 (°/s) */
    float out_p, out_r;        /* duty */
    float ff_spd, ff_ang;      /* 前馈: 速度(cm/s) 角度(°) */
} bal_dbg_t;

void  bal_init(void);
void  bal_sync_params(void);
void  bal_loop(const imu_data_t *imu);
void  bal_reset(void);
float bal_pitch(void);
float bal_roll(void);
void  bal_set(float pitch_angle, float roll_angle);
void  bal_set_spd(float fwd_spd, float left_spd);  /* 直设速度目标 */
void  bal_set_pos(float fwd_cm, float left_cm);    /* 直设位置目标 (阶跃测试) */
void  bal_add_spd_ff(float fwd, float left);
void  bal_add_ang_ff(float pitch_deg, float roll_deg);
void  bal_set_car_ff(float a_n, float a_w);  /* 车端世界加速度 → 前馈角度 */
void  bal_freeze(void);
void  bal_thaw(void);
void  bal_get_dbg(bal_dbg_t *d);
void  bal_print_csv(const attitude_t *att, const float gyro[2]);
