#include "mixer.h"
#include "hal/motor/hal_motor.h"
#include "app/controller/balance/balance.h"
#include "app/controller/turn/turn.h"
#include "app/controller/height/height.h"
#include "app/state/state.h"
#include "utils/utils.h"

/* ── 混控矩阵: FR, BR, BL, FL (X 型) ──
 *   cmd = base + H*mh + P*mp + R*mr + Y*my              */
static const int8 s_mix[4][4] = {
    /*   P   R   Y   H  */
    {   -1, -1, -1,  1 },  /* FR */
    {    1, -1,  1,  1 },  /* BR */
    {    1,  1, -1,  1 },  /* BL */
    {   -1,  1,  1,  1 },  /* FL */
};

static struct {
    float hover;
    float disarm;
    uint8 armed;
} s_mixer;

/* ── 油门冗余量: min(base, 1-base) ── */
static float headroom(float base)
{
    float r = (base < 1.0f - base) ? base : (1.0f - base);
    return (r > 0.0f) ? r : 0.0f;
}

/* ═══════════════════════════════════════════════════════
 *  公开 API
 * ═══════════════════════════════════════════════════════ */

void mixer_set_hover_duty(float duty)
{
    if (duty < 0.0f) duty = 0.0f;
    if (duty > 1.0f) duty = 1.0f;
    s_mixer.hover = duty;
}

void mixer_init(void)
{
    balance_init();
    turn_init();
    height_init();
    s_mixer.hover  = 0.0f;
    s_mixer.disarm = 0.0f;
    s_mixer.armed  = state_get_flag();
}

void mixer_control_loop(void)
{
    uint8 enabled = state_get_flag();

    if (!enabled) {
        if (s_mixer.armed) {
            balance_reset(); turn_reset(); height_reset();
            s_mixer.armed = 0;
        }
        hal_motor_set_all(s_mixer.disarm, s_mixer.disarm,
                          s_mixer.disarm, s_mixer.disarm);
        return;
    }
    if (!s_mixer.armed) {
        balance_reset(); turn_reset(); height_reset();
        s_mixer.armed = 1;
    }

    balance_control_loop();
    turn_control_loop();
    height_control_loop();

    float p = balance_get_pitch_output();
    float r = balance_get_roll_output();
    float y = turn_get_output();
    float h = height_get_throttle_output();
    float base  = s_mixer.hover;
    float limit = headroom(base);

    float bal = fabsf(p) + fabsf(r);
    if (limit <= 0.0f || bal >= limit) balance_freeze();
    else                               balance_thaw();

    float remain;
    if (limit > 0.0f) {
        normalize_2f(&p, &r, limit);
        remain = limit - (fabsf(p) + fabsf(r));
        if (remain < 0.0f) remain = 0.0f;
    } else {
        p = r = remain = 0.0f;
    }

    if (remain <= 0.0f || fabsf(y) >= remain) turn_freeze();
    else                                       turn_thaw();

    if (remain > 0.0f) CLAMP(y, -remain, remain);
    else               y = 0.0f;

    if (limit < 0.05f && fabsf(h) > 0.01f) height_freeze();
    else                                    height_thaw();

    float cmd[4] = { p, r, y, h };
    float m[4];
    for (int i = 0; i < 4; i++) {
        float duty = base;
        for (int j = 0; j < 4; j++) duty += (float)s_mix[i][j] * cmd[j];
        if (duty < 0.0f) duty = 0.0f;
        if (duty > 1.0f) duty = 1.0f;
        m[i] = (float)duty;
    }
    hal_motor_set_all(m[0], m[1], m[2], m[3]);
}
