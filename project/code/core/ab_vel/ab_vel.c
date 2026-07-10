#include "ab_vel.h"
#include "app/gcs_comm/gcs_comm.h"
#include "core/filter/filter.h"
#include <string.h>

static float s_pos_f, s_pos_l;       /* 机体系位置 (cm, 前/左) */
static float s_vel_f, s_vel_l;       /* 机体系速度 (cm/s) */
static bw2_t s_bw2_fwd, s_bw2_left;  /* 输入低通 */

void ab_vel_init(void)
{
    s_pos_f = s_pos_l = 0.0f;
    s_vel_f = s_vel_l = 0.0f;
    bw2_init(&s_bw2_fwd,  50.0f, gcs_param[PID_AB_BW2_FC]);
    bw2_init(&s_bw2_left, 50.0f, gcs_param[PID_AB_BW2_FC]);
}


void ab_vel_update(float body_fwd, float body_left, uint8 has_obs, float dt)
{
    float alpha = gcs_param[PID_AB_ALPHA];
    float beta  = gcs_param[PID_AB_BETA];

    /* bw2 低通滤波输入 */
    body_fwd  = bw2_calc(&s_bw2_fwd,  body_fwd);
    body_left = bw2_calc(&s_bw2_left, body_left);

    /* predict: 匀速外推 */
    s_pos_f += s_vel_f * dt;
    s_pos_l += s_vel_l * dt;

    if (has_obs) {
        float err_f = body_fwd - s_pos_f;
        float err_l = body_left - s_pos_l;

        s_pos_f += alpha * err_f;
        s_pos_l += alpha * err_l;
        s_vel_f += beta  * err_f / dt;
        s_vel_l += beta  * err_l / dt;
    } else {
        s_vel_f = s_vel_l = 0.0f;
    }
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
