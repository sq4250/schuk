#include "trajectory.h"
#include "config.h"
#include "utils/utils.h"
#include <math.h>

/* ═══════════════════════════════════════════════════════
 *  梯形速度剖面 — 纯开环, 基于虚拟里程
 *
 *  启动时锁死:
 *    - 方向向量 (dir_n, dir_w)
 *    - 总距离 (total_dist)
 *
 *  每帧推进虚拟里程 traveled += v·dt,
 *  剩余距离 = total_dist - traveled (不依赖实际位置).
 *  到达后 phase=DONE, v=0.
 *
 *  刹车距离:
 *    d_brake = v² / (2·a)
 *
 *  切相:
 *    ACCEL:  v < V_MAX 且 traveled + d_brake(v) < total_dist
 *    CRUISE: v >= V_MAX 且 traveled + d_brake(V_MAX) < total_dist
 *    DECEL:  traveled + d_brake(v) >= total_dist
 *    DONE:   traveled >= total_dist
 * ═══════════════════════════════════════════════════════ */

enum { PHASE_IDLE = 0, PHASE_ACCEL, PHASE_CRUISE, PHASE_DECEL, PHASE_DONE };

static float s_v_max, s_accel;
static float s_total_dist, s_traveled;
static float s_cur_speed;
static float s_dir_n, s_dir_w;
static uint8 s_phase;

void traj_init(void) {
    s_v_max       = TRAJ_V_MAX;
    s_accel       = TRAJ_A_MAX;
    s_phase       = PHASE_IDLE;
    s_cur_speed   = 0.0f;
    s_total_dist  = 0.0f;
    s_traveled    = 0.0f;
}

void traj_set_target(float start_n, float start_w, float target_n, float target_w) {
    float dn = target_n - start_n;
    float dw = target_w - start_w;
    s_total_dist = sqrtf(dn * dn + dw * dw);

    if (s_total_dist > 1e-6f) {
        float inv = 1.0f / s_total_dist;
        s_dir_n = dn * inv;
        s_dir_w = dw * inv;
        s_phase     = PHASE_ACCEL;
    } else {
        s_dir_n = s_dir_w = 0.0f;
        s_phase     = PHASE_DONE;
    }
    s_cur_speed = 0.0f;
    s_traveled  = 0.0f;
}

void traj_update(float dt, float *vn, float *vw) {
    if (s_phase == PHASE_IDLE || s_phase == PHASE_DONE) {
        *vn = 0.0f; *vw = 0.0f;
        return;
    }

    float remaining = s_total_dist - s_traveled;
    float d_brake   = (s_cur_speed * s_cur_speed) / (2.0f * s_accel + 1e-9f);

    switch (s_phase) {
    case PHASE_ACCEL:
        s_cur_speed += s_accel * dt;
        if (s_cur_speed >= s_v_max) {
            s_cur_speed = s_v_max;
            s_phase     = PHASE_CRUISE;
        }
        if (remaining <= d_brake) {
            s_phase = PHASE_DECEL;
        }
        break;

    case PHASE_CRUISE:
        if (remaining <= d_brake) {
            s_phase = PHASE_DECEL;
        }
        break;

    case PHASE_DECEL:
        s_cur_speed -= s_accel * dt;
        if (s_cur_speed <= 0.0f) {
            s_cur_speed = 0.0f;
        }
        /* 剩余距离跑完或速度归零 → 到达 */
        if (s_traveled >= s_total_dist || s_cur_speed <= 0.0f) {
            s_cur_speed = 0.0f;
            s_phase     = PHASE_DONE;
        }
        break;

    default:
        break;
    }

    s_traveled += s_cur_speed * dt;
    *vn = s_dir_n * s_cur_speed;
    *vw = s_dir_w * s_cur_speed;
}

uint8 traj_done(void)  { return s_phase == PHASE_DONE; }
uint8 traj_phase(void) { return s_phase; }

float traj_get_v_max(void)  { return s_v_max; }
void  traj_set_v_max(float v) { s_v_max = v; }
float traj_get_accel(void)  { return s_accel; }
void  traj_set_accel(float a) { s_accel = a; }

void traj_get_vel_nw(float *vn, float *vw) {
    /* 返回当前规划速度, IDLE/DONE 返回 0 */
    if (s_phase == PHASE_IDLE || s_phase == PHASE_DONE) {
        *vn = 0.0f; *vw = 0.0f;
    } else {
        *vn = s_dir_n * s_cur_speed;
        *vw = s_dir_w * s_cur_speed;
    }
}

void traj_get_accel_nw(float *an, float *aw) {
    switch (s_phase) {
    case PHASE_ACCEL: /* +a 沿方向 */
        *an =  s_dir_n * s_accel; *aw =  s_dir_w * s_accel; break;
    case PHASE_DECEL: /* -a 沿方向(减速) */
        *an = -s_dir_n * s_accel; *aw = -s_dir_w * s_accel; break;
    default:           /* CRUISE/IDLE/DONE */
        *an = 0.0f; *aw = 0.0f; break;
    }
}
