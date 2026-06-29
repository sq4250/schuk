#include "height.h"
#include "core/attitude/attitude.h"
#include "core/vert_estimator/vert_estimator.h"
#include "config.h"
#include <math.h>

typedef struct {
    pid_t vel, hgt;
    float ref_vel, ref_hgt, fb_vel, fb_hgt, out;
    filter_bw2_t bw2_vel, bw2_dvel, bw2_hgt, bw2_dhgt;
} hgt_t;

static hgt_t h;

static inline float get_accel(const imu_data_t *imu) {
    attitude_t *att = attitude_get();
    float r = att->roll * DEG_TO_RAD_F, p = att->pitch * DEG_TO_RAD_F;
    float cr = cosf(r), sr = sinf(r), cp = cosf(p), sp = sinf(p);
    float gz = -sp*imu->accel_x + sr*cp*imu->accel_y + cr*cp*imu->accel_z;  /* G */
    return (gz - 1.0f) * 1000.0f;  /* cm/s², 与 vert_estimator 统一 */
}

void hgt_init(void) {
    static const pid_param_t hp = {HGT_HEIGHT_PID_KP,HGT_HEIGHT_PID_KI,HGT_HEIGHT_PID_KD,HGT_HEIGHT_PERIOD};
    static const pid_param_t vp = {HGT_VEL_PID_KP,HGT_VEL_PID_KI,HGT_VEL_PID_KD,HGT_VEL_PERIOD};
    pid_init(&h.hgt, &hp); pid_init(&h.vel, &vp);
    float fs_h = 1000.f/HGT_HEIGHT_PERIOD, fs_v = 1000.f/HGT_VEL_PERIOD;
    bw2_init(&h.bw2_hgt,  fs_h, HGT_HEIGHT_BW2_FC);
    bw2_init(&h.bw2_dhgt, fs_h, HGT_HEIGHT_D_BW2_FC);
    bw2_init(&h.bw2_vel,  fs_v, HGT_VEL_BW2_FC);
    bw2_init(&h.bw2_dvel, fs_v, HGT_VEL_D_BW2_FC);
}

void hgt_reset(void) { pid_reset(&h.vel); pid_reset(&h.hgt); memset(&h, 0, sizeof(h)); }

void hgt_loop(const imu_data_t *imu) {
    static uint16 t_hgt, t_vel;

    if (++t_hgt >= h.hgt.param.period || !h.hgt.param.period) {
        t_hgt = 0;
        /* 观测器统一提供高度 + 速度, 不再直接读 TOF */
        h.fb_hgt = bw2_calc(&h.bw2_hgt, vert_estimator_position());
        h.ref_vel = pid_run(&h.hgt, h.ref_hgt - h.fb_hgt,
                            bw2_calc(&h.bw2_dhgt, -vert_estimator_velocity()));
    }
#if 0 /* ── 备用: 原始单点 TOF 直读 (commit b3684e5) ──
         需要旧 tof_data_t { float height; uint32 seq; uint8 fresh; } 接口配合 */
    if (++t_hgt >= h.hgt.param.period || !h.hgt.param.period) {
        t_hgt = 0;
        tof_data_t tof = hal_tof_read();
        if (!tof.fresh) { h.ref_vel = 0.f; return; }
        h.fb_hgt = bw2_calc(&h.bw2_hgt, HW_TOF_CEILING_CM - tof.height);
        h.ref_vel = pid_run(&h.hgt, h.ref_hgt - h.fb_hgt,
                            bw2_calc(&h.bw2_dhgt, -vert_estimator_velocity()));
    }
#endif
    if (++t_vel >= h.vel.param.period || !h.vel.param.period) {
        t_vel = 0;
        float acc = get_accel(imu);
        h.fb_vel = bw2_calc(&h.bw2_vel, vert_estimator_velocity());
        h.out = pid_run(&h.vel, h.ref_vel - h.fb_vel,
                        acc ? bw2_calc(&h.bw2_dvel, acc) : 0.f);
    }
}

float hgt_out(void) { return h.out; }
void  hgt_set(float target) { h.ref_hgt = target; }
float hgt_get(void) { return h.ref_hgt; }
void  hgt_freeze(void) { pid_freeze(&h.hgt); pid_freeze(&h.vel); }
void  hgt_thaw(void)  { pid_thaw(&h.hgt);  pid_thaw(&h.vel); }
