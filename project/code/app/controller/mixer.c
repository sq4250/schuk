#include "mixer.h"
#include "hal/motor/hal_motor.h"
#include "app/controller/balance/balance.h"
#include "app/controller/turn/turn.h"
#include "app/controller/height/height.h"
#include "app/state/state.h"
#include "app/gcs_comm/gcs_comm.h"
#include "utils/utils.h"

static const int8 s_mix[4][4] = {
    {-1,-1,-1,1}, {1,-1,1,1}, {1,1,-1,1}, {-1,1,1,1}, /* FR,BR,BL,FL */
};
static struct { uint8 armed; } m;

static inline float headroom(float base) {
    float r = base < 1.f-base ? base : 1.f-base;
    return r > 0.f ? r : 0.f;
}

void mix_init(void) { bal_init(); trn_init(); hgt_init(); m.armed = state_get_flag(); }

void mix_loop(const imu_data_t *imu) {
    uint8 en = state_get_flag();
    if (!en) {
        if (m.armed) { bal_reset(); trn_reset(); hgt_reset(); m.armed = 0; }
        hal_motor_set_all(0,0,0,0);
        return;
    }
    if (!m.armed) { bal_reset(); trn_reset(); hgt_reset(); m.armed = 1; }

    bal_loop(imu); trn_loop(imu); hgt_loop(imu);

    float p = -bal_pitch(), r = -bal_roll(), y = trn_out(), hgt = hgt_out();
    float base = gcs_param[PID_HOVER_DUTY];
    if (base < 0.f) base = 0.f; if (base > 1.f) base = 1.f;
    float limit = headroom(base);
    float bal = fabsf(p) + fabsf(r);

    if (!limit || bal >= limit) bal_freeze(); else bal_thaw();
    float remain = 0.f;
    if (limit > 0.f) { normalize_2f(&p,&r,limit); remain = limit - (fabsf(p)+fabsf(r)); }
    else p = r = 0.f;
    if (!remain || fabsf(y) >= remain) trn_freeze(); else trn_thaw();
    if (remain > 0.f) CLAMP(y, -remain, remain); else y = 0.f;
    if (limit < .05f) hgt_freeze(); else hgt_thaw();

    float cmd[4] = {p,r,y,hgt}, mtr[4];
    for (int i = 0; i < 4; i++) {
        float d = base;
        for (int j = 0; j < 4; j++) d += (float)s_mix[i][j] * cmd[j];
        if (d < 0.f) d = 0.f; if (d > 1.f) d = 1.f;
        mtr[i] = d;
    }
    hal_motor_set_all(mtr[0],mtr[1],mtr[2],mtr[3]);
}
