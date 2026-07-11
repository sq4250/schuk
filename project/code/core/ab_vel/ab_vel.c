#include "ab_vel.h"
#include "app/gcs_comm/gcs_comm.h"
#include "core/filter/filter.h"
#include <string.h>

static float s_pos_f, s_pos_l;       /* α-β 位置 (cm) */
static float s_vel_f, s_vel_l;       /* α-β 速度 (cm/s) */
static be2_t s_lpf_fwd, s_lpf_left;  /* 输入贝塞尔低通 */

void ab_vel_init(void)
{
    s_pos_f = s_pos_l = 0.0f;
    s_vel_f = s_vel_l = 0.0f;
    be2_init(&s_lpf_fwd,  100.0f, 10.0f);
    be2_init(&s_lpf_left, 100.0f, 10.0f);
}


void ab_vel_update(float body_fwd, float body_left, uint8 has_obs, float dt)
{
    static uint8 s_was_lost = 1;
    float alpha = 0.2f;
    float beta  = 0.008f;

    /* 贝塞尔低通 */
    body_fwd  = be2_calc(&s_lpf_fwd,  body_fwd);
    body_left = be2_calc(&s_lpf_left, body_left);

    if (has_obs) {
        if (s_was_lost) {
            /* 重新获取: 位置跳到观测, 速度归零, 干净重启 */
            s_pos_f = body_fwd;
            s_pos_l = body_left;
            s_vel_f = 0.0f;
            s_vel_l = 0.0f;
        } else {
            /* 正常 α-β: predict + correct */
            s_pos_f += s_vel_f * dt;
            s_pos_l += s_vel_l * dt;
            float err_f = body_fwd - s_pos_f;
            float err_l = body_left - s_pos_l;
            s_pos_f += alpha * err_f;
            s_pos_l += alpha * err_l;
            s_vel_f += beta  * err_f / dt;
            s_vel_l += beta  * err_l / dt;
        }
    } else {
        /* 丢失: 只 predict, 速度冻结 */
        s_pos_f += s_vel_f * dt;
        s_pos_l += s_vel_l * dt;
    }
    s_was_lost = !has_obs;
}

const drone_world_state_t *ab_vel_get(void)
{
    static drone_world_state_t d;
    memset(&d, 0, sizeof(d));
    d.body_fwd  = s_pos_f;
    d.body_left = s_pos_l;
    d.body_vf   = s_vel_f;
    d.body_vl   = s_vel_l;
    return &d;
}
