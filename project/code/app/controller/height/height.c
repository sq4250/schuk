#include "height.h"
#include "core/attitude/attitude.h"
#include "core/vert_estimator/vert_estimator.h"
#include "app/gcs_comm/gcs_comm.h"
#include "config.h"
#include <math.h>

typedef struct {
    pid_t vel, hgt;
    float ref_vel, ref_hgt, fb_vel, fb_hgt, out;
    filter_bw2_t bw2_vel, bw2_dvel, bw2_hgt, bw2_dhgt;
} hgt_t;

static hgt_t h;

void hgt_init(void) {
    static const pid_param_t hp = {HGT_HEIGHT_PID_KP,HGT_HEIGHT_PID_KI,HGT_HEIGHT_PID_KD,HGT_HEIGHT_PERIOD};
    static const pid_param_t vp = {HGT_VEL_PID_KP,HGT_VEL_PID_KI,HGT_VEL_PID_KD,HGT_VEL_PERIOD};
    pid_init(&h.hgt, &hp); pid_init(&h.vel, &vp);
    float fs_h = 1000.f/HGT_HEIGHT_PERIOD, fs_v = 1000.f/HGT_VEL_PERIOD;
    filter_bw2_init(&h.bw2_hgt,  fs_h, HGT_HEIGHT_BW2_FC);
    filter_bw2_init(&h.bw2_dhgt, fs_h, HGT_HEIGHT_D_BW2_FC);
    filter_bw2_init(&h.bw2_vel,  fs_v, HGT_VEL_BW2_FC);
    filter_bw2_init(&h.bw2_dvel, fs_v, HGT_VEL_D_BW2_FC);
}

void hgt_sync_params(void) {
    #define TUNE(pid, kp_id, ki_id, kd_id, per_id) do {     \
        pid_tune((pid), gcs_param[kp_id], gcs_param[ki_id], gcs_param[kd_id]); \
        (pid)->param.period = (int32)gcs_param[per_id];      \
    } while(0)

    TUNE(&h.hgt, PID_HGT_HEIGHT_KP, PID_HGT_HEIGHT_KI, PID_HGT_HEIGHT_KD, PID_HGT_HEIGHT_PERIOD);
    TUNE(&h.vel, PID_HGT_VEL_KP,    PID_HGT_VEL_KI,    PID_HGT_VEL_KD,    PID_HGT_VEL_PERIOD);
    #undef TUNE

    float fs_h = 1000.f/gcs_param[PID_HGT_HEIGHT_PERIOD], fs_v = 1000.f/gcs_param[PID_HGT_VEL_PERIOD];
    filter_bw2_init(&h.bw2_hgt,  fs_h, gcs_param[PID_HGT_HEIGHT_BW2_FC]);
    filter_bw2_init(&h.bw2_dhgt, fs_h, gcs_param[PID_HGT_HEIGHT_D_BW2_FC]);
    filter_bw2_init(&h.bw2_vel,  fs_v, gcs_param[PID_HGT_VEL_BW2_FC]);
    filter_bw2_init(&h.bw2_dvel, fs_v, gcs_param[PID_HGT_VEL_D_BW2_FC]);
}

void hgt_reset(void) {
    pid_reset(&h.vel); pid_reset(&h.hgt);
    h.bw2_hgt.x1 = h.bw2_hgt.x2 = h.bw2_hgt.y1 = h.bw2_hgt.y2 = 0.f;
    h.bw2_dhgt.x1 = h.bw2_dhgt.x2 = h.bw2_dhgt.y1 = h.bw2_dhgt.y2 = 0.f;
    h.bw2_vel.x1 = h.bw2_vel.x2 = h.bw2_vel.y1 = h.bw2_vel.y2 = 0.f;
    h.bw2_dvel.x1 = h.bw2_dvel.x2 = h.bw2_dvel.y1 = h.bw2_dvel.y2 = 0.f;
    h.ref_vel = 0.f; h.fb_vel = 0.f; h.fb_hgt = 0.f; h.out = 0.f;
}

void hgt_loop(const imu_data_t *imu) {
    (void)imu;
    static uint16 t_hgt, t_vel;

    if (++t_hgt >= h.hgt.param.period || !h.hgt.param.period) {
        t_hgt = 0;
        if (gcs_loop_enable & LOOP_HGT_HGT) {
        /* 观测器统一提供高度 + 速度, 不再直接读 TOF */
        h.fb_hgt = filter_bw2_calc(&h.bw2_hgt, vert_estimator_position());
        {
        float err = h.ref_hgt - h.fb_hgt;
        float raw = err - h.hgt.last_error;
        h.ref_vel = pid_run(&h.hgt, err,
                            filter_bw2_calc(&h.bw2_dhgt, raw));
        }
        } else {
            pid_freeze(&h.hgt);
        }
    }
#if 0 /* ── 备用: 原始单点 TOF 直读 (commit b3684e5) ──
         需要旧 tof_data_t { float height; uint32 seq; uint8 fresh; } 接口配合 */
    if (++t_hgt >= h.hgt.param.period || !h.hgt.param.period) {
        t_hgt = 0;
        tof_data_t tof = hal_tof_read();
        if (!tof.fresh) { h.ref_vel = 0.f; return; }
        h.fb_hgt = filter_bw2_calc(&h.bw2_hgt, HW_TOF_CEILING_CM - tof.height);
        h.ref_vel = pid_run(&h.hgt, h.ref_hgt - h.fb_hgt,
                            filter_bw2_calc(&h.bw2_dhgt, -vert_estimator_velocity()));
    }
#endif
    if (++t_vel >= h.vel.param.period || !h.vel.param.period) {
        t_vel = 0;
        if (gcs_loop_enable & LOOP_HGT_VEL) {
        h.fb_vel = filter_bw2_calc(&h.bw2_vel, vert_estimator_velocity());
        float err = h.ref_vel - h.fb_vel;
        float raw = err - h.vel.last_error;
        h.out = pid_run(&h.vel, err,
                        filter_bw2_calc(&h.bw2_dvel, raw));
        } else {
            pid_freeze(&h.vel);
            h.out = 0.f;
        }
    }
}

float hgt_out(void) { return h.out; }
void  hgt_set(float target) { h.ref_hgt = target; }
float hgt_get(void) { return h.ref_hgt; }
void  hgt_freeze(void) { pid_freeze(&h.hgt); pid_freeze(&h.vel); }
void  hgt_thaw(void)  { pid_thaw(&h.hgt);  pid_thaw(&h.vel); }
