#include "mixer.h"
#include "hal/motor/hal_motor.h"
#include "app/controller/balance/balance.h"
#include "app/controller/turn/turn.h"
#include "app/controller/height/height.h"
#include "app/state/state.h"
#include "app/gcs_comm/gcs_comm.h"
#include "utils/utils.h"

#define MOTOR_MIN_DUTY  0.10f

static const int8 s_mix[4][4] = {
    {-1,-1,-1,1}, {1,-1,1,1}, {1,1,-1,1}, {-1,1,1,1}, /* FR,BR,BL,FL */
};
static struct { uint8 armed; } m;

static inline float headroom(float base) {
    float lo = base - MOTOR_MIN_DUTY;
    float hi = 1.f - base;
    float r  = lo < hi ? lo : hi;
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

    float p = bal_pitch(), r = bal_roll(), y = trn_out(), t = hgt_out();
    float base = gcs_param[PID_HOVER_DUTY];
    if (base < 0.f) base = 0.f; if (base > 1.f) base = 1.f;

    /* ── 平衡: 优先分配 headroom ── */
    float lim = headroom(base);
    float use = fabsf(p) + fabsf(r);
    if (!lim || use >= lim) bal_freeze(); else bal_thaw();

    float rem = 0.f;
    if (lim > 0.f) { normalize_2f(&p, &r, lim); rem = lim - (fabsf(p) + fabsf(r)); }
    else p = r = 0.f;

    /* ── 转向: 分配剩余 headroom ── */
    if (!rem || fabsf(y) >= rem) trn_freeze(); else trn_thaw();
    if (rem > 0.f) CLAMP(y, -rem, rem); else y = 0.f;

    /* ── 高度: 集体油门余量, 超出则 anti-windup ── */
    {
        float mx = base, mn = base;
        for (int i = 0; i < 4; i++) {
            float d = base + s_mix[i][0]*p + s_mix[i][1]*r + s_mix[i][2]*y;
            if (d > mx) mx = d;
            if (d < mn) mn = d;
        }
        float up = 1.f - mx, dn = mn - MOTOR_MIN_DUTY;
        if (t > up || t < -dn) hgt_freeze(); else hgt_thaw();
        CLAMP(t, -dn, up);
    }

    /* ── 混控输出 ── */
    float mtr[4];
    for (int i = 0; i < 4; i++) {
        float d = base + s_mix[i][0]*p + s_mix[i][1]*r
                       + s_mix[i][2]*y + s_mix[i][3]*t;
        if (d < MOTOR_MIN_DUTY) d = MOTOR_MIN_DUTY;
        if (d > 1.f)           d = 1.f;
        mtr[i] = d;
    }
    hal_motor_set_all(mtr[0], mtr[1], mtr[2], mtr[3]);
}
