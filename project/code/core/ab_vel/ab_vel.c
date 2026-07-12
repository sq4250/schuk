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
    float alpha = 0.2f;
    float beta  = 0.008f;  /* 速度收敛 ~1.25s */

    /* 贝塞尔低通 */
    body_fwd  = be2_calc(&s_lpf_fwd,  body_fwd);
    body_left = be2_calc(&s_lpf_left, body_left);

    /* predict: 用当前速度递推位置 (有观测和无观测都做) */
    s_pos_f += s_vel_f * dt;
    s_pos_l += s_vel_l * dt;

    if (has_obs) {
        /* correct: α-β 更新, 平滑收敛不会跳 */
        float err_f = body_fwd - s_pos_f;
        float err_l = body_left - s_pos_l;
        s_pos_f += alpha * err_f;
        s_pos_l += alpha * err_l;
        s_vel_f += beta  * err_f / dt;
        s_vel_l += beta  * err_l / dt;
    }
    /* 无观测: 纯 predict, 速度冻结. 再获取时 predict 的位
       置可能偏离, α-β 自己平滑拉回来, 不硬跳. */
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