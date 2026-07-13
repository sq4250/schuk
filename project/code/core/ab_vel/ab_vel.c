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
static filter_ab_t s_ab_fwd, s_ab_left;  /* α-β 滤波器 */

void ab_vel_init(void)
{
    s_pos_f = s_pos_l = 0.0f;
    s_vel_f = s_vel_l = 0.0f;
    filter_bw2_init(&s_bw2_fwd,  100.0f, 50.0f);
    filter_bw2_init(&s_bw2_left, 100.0f, 50.0f);

    filter_median_init(&s_median_fwd, 3);
    filter_median_init(&s_median_left, 3);

    /*
     * α-β 参数:
     *   α=0.3  — 位置平滑 (不变)
     *   β=0.025 — 速度跟踪 (原 0.008, 提高 3.1x)
     *   dt=0.015s — 匹配视觉帧间隔
     *
     *   Bennett 关系: 对 α=0.3, β_opt=0.053. 当前 β=0.025 是保守起步值,
     *   速度时间常数 τ=dt/β=0.6s (原 1.9s). 如果速度反馈仍然滞后,
     *   逐步增加到 0.03→0.035→0.04; 如果太快抖了, 往下降.
     *   配套调优: GCS 中 BAL_SPEED_BW2_FC 可降至 18-20Hz 压噪声.
     */
    filter_ab_init(&s_ab_fwd, 0.5f, 0.004f, 0.01f);
    filter_ab_init(&s_ab_left, 0.5f, 0.004f, 0.01f);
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

    /* α-β 滤波 */
    s_pos_f  = filter_ab_calc(&s_ab_fwd,  bw2_fwd);
    s_pos_l = filter_ab_calc(&s_ab_left, bw2_left);

    s_vel_f  = filter_ab_get_vel(&s_ab_fwd);
    s_vel_l = filter_ab_get_vel(&s_ab_left);
}

const drone_world_state_t *ab_vel_get(void)
{
    static drone_world_state_t d;
    memset(&d, 0, sizeof(d));

    /* 超时: 目标丢失 → 速度归零, 位置保持最后值 */
    uint8 stale = (s_tick > AB_VEL_TIMEOUT_MS) ? 1 : 0;

    d.body_fwd  = s_pos_f;
    d.body_left = s_pos_l;
    d.body_vf   = stale ? 0.0f : s_vel_f;
    d.body_vl   = stale ? 0.0f : s_vel_l;
    return &d;
}