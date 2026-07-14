#include "ab_vel.h"
#include "app/gcs_comm/gcs_comm.h"
#include "core/filter/filter.h"
#include <string.h>

static float s_pos_f, s_pos_l;       /* α-β 位置 (cm) */
static float s_vel_f, s_vel_l;       /* α-β 速度 (cm/s) */

#define AB_VEL_TIMEOUT_MS 200  /* 丢帧超时 ms → 归零速度 */

static uint16 s_tick;           /* 距上次 update 的毫秒数 (1kHz tick) */

static filter_bw2_t s_bw2_fwd, s_bw2_left;  /* 输入带宽低通 */
static filter_median_t s_median_fwd, s_median_left; /* 旋转补偿中值滤波 */
static filter_td_t s_td_fwd, s_td_left;  /* 跟踪微分器 */

void ab_vel_init(void)
{
    s_pos_f = s_pos_l = 0.0f;
    s_vel_f = s_vel_l = 0.0f;
    filter_bw2_init(&s_bw2_fwd,  100.0f, 50.0f);
    filter_bw2_init(&s_bw2_left, 100.0f, 10.0f);

    filter_median_init(&s_median_fwd, 3);
    filter_median_init(&s_median_left, 3);

    /*
     * TD (跟踪微分器) 参数:
     *   r    = 加速度上限 (cm/s²). 太小→滞后, 太大→噪声.
     *   h    = 采样周期  0.01s (匹配视觉帧间隔 ~100Hz)
     *   h0   = 滤波因子,  通常 3~10×h. 越大越平滑但延迟越大.
     *
     *   起步值: r=200, h0=0.05 (5×h, 适中)
     *   调参:
     *     - 抖动太大 → 增大 h0 (如 0.07→0.10)
     *     - 滞后太多 → 增大 r  (如 300→500)
     *     - 有抖振   → 减小 r
     */
    filter_td_init(&s_td_fwd,  200.0f, 0.01f, 0.05f);
    filter_td_init(&s_td_left, 200.0f, 0.01f, 0.05f);
}


void ab_vel_tick(void)
{
    s_tick++;  /* 1kHz, bearing_update 调用 */
}

void ab_vel_update(float body_fwd, float body_left)
{
    s_tick = 0;  /* 有新视觉帧, 复位丢帧计数 */

    /* 中值滤波 */
    float m_fwd  = filter_median_calc(&s_median_fwd,  body_fwd);
    float m_left = filter_median_calc(&s_median_left, body_left);

    /* 带宽低通滤波 */
    float bw2_fwd  = filter_bw2_calc(&s_bw2_fwd,  m_fwd);
    float bw2_left = filter_bw2_calc(&s_bw2_left, m_left);

    /* TD 滤波 */
    s_pos_f  = filter_td_calc(&s_td_fwd,  bw2_fwd);
    s_pos_l = filter_td_calc(&s_td_left, bw2_left);

    s_vel_f  = filter_td_get_vel(&s_td_fwd);
    s_vel_l = filter_td_get_vel(&s_td_left);
}

void ab_vel_sync_params(void) {
    float rf = gcs_param[PID_AB_TD_R_FWD];
    float hf = gcs_param[PID_AB_TD_H0_FWD];
    float rl = gcs_param[PID_AB_TD_R_LEFT];
    float hl = gcs_param[PID_AB_TD_H0_LEFT];
    if (rf < 10.0f) rf = 10.0f; if (hf < 0.005f) hf = 0.005f;
    if (rl < 10.0f) rl = 10.0f; if (hl < 0.005f) hl = 0.005f;
    s_td_fwd.r = rf;   s_td_fwd.h0 = hf;
    s_td_left.r = rl;  s_td_left.h0 = hl;
}

const drone_world_state_t *ab_vel_get(void)
{
    static drone_world_state_t d;
    memset(&d, 0, sizeof(d));

    /* 超时不再归零: 视觉丢帧时保持上次速度估计 */
    d.body_fwd  = s_pos_f;
    d.body_left = s_pos_l;
    d.body_vf   = s_vel_f;
    d.body_vl   = s_vel_l;
    return &d;
}
