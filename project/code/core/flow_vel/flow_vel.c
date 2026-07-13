#include "flow_vel.h"
#include "utils/phys_const.h"
#include "core/filter/filter.h"
#include <string.h>
#include <math.h>

/* ═══════════════════════════════════════════════════════
 *  光流法速度:
 *    1. CTU 公式补偿 ray 角度 (移除旋转贡献)
 *    2. 补偿后 ray → ray2_to_ground (外部做, 倾斜相机几何)
 *    3. 帧间差分地面位置 → BW2 低通 → 速度
 * ═══════════════════════════════════════════════════════ */

static float s_vf, s_vl;
static float s_R[9];  /* R_c2b 相机→机体 */
static float s_fc;

static filter_bw2_t s_bw2_vf, s_bw2_vl;

#define FLOW_SAMPLE_FREQ  100.0f

void flow_vel_init(const float R_c2b[9], float bw2_fc) {
    memcpy(s_R, R_c2b, 9 * sizeof(float));
    s_vf = s_vl = 0.0f;
    s_fc = bw2_fc;
    filter_bw2_init(&s_bw2_vf, FLOW_SAMPLE_FREQ, s_fc);
    filter_bw2_init(&s_bw2_vl, FLOW_SAMPLE_FREQ, s_fc);
}

void flow_vel_set_fc(float fc) {
    s_fc = fc;
    filter_bw2_init(&s_bw2_vf, FLOW_SAMPLE_FREQ, s_fc);
    filter_bw2_init(&s_bw2_vl, FLOW_SAMPLE_FREQ, s_fc);
}

/* ═══════════════════════════════════════════════════════
 *  CTU 角度补偿: crx_corr = crx - dcrx_rot × dt
 * ═══════════════════════════════════════════════════════ */
void flow_vel_correct(float crx, float cry, const float gyro_body[3], float dt,
                      float *crx_corr, float *cry_corr) {
    /* body gyro → camera frame, °/s → rad/s */
    float wx_c = (s_R[0]*gyro_body[0] + s_R[1]*gyro_body[1] + s_R[2]*gyro_body[2]) * DEG_TO_RAD_F;
    float wy_c = (s_R[3]*gyro_body[0] + s_R[4]*gyro_body[1] + s_R[5]*gyro_body[2]) * DEG_TO_RAD_F;
    float wz_c = (s_R[6]*gyro_body[0] + s_R[7]*gyro_body[1] + s_R[8]*gyro_body[2]) * DEG_TO_RAD_F;

    float crx2 = crx * crx, cry2 = cry * cry, crx_cry = crx * cry;
    float dcrx_rot = -crx_cry * wx_c + (1.0f + crx2) * wy_c - cry * wz_c;
    float dcry_rot = -(1.0f + cry2) * wx_c + crx_cry * wy_c + crx * wz_c;

    *crx_corr = crx - dcrx_rot * dt;
    *cry_corr = cry - dcry_rot * dt;
}

/* ═══════════════════════════════════════════════════════
 *  喂入地面投影位置, 帧间差分 → BW2
 * ═══════════════════════════════════════════════════════ */
void flow_vel_feed(float v_fwd, float v_left, float dt) {
    static float prev_fwd, prev_left;
    static uint8 has_prev;

    if (!has_prev) {
        prev_fwd = v_fwd; prev_left = v_left; has_prev = 1; return;
    }
    if (dt < 0.001f) return;

    float dvf = (v_fwd  - prev_fwd)  / dt;
    float dvl = (v_left - prev_left) / dt;
    prev_fwd  = v_fwd;
    prev_left = v_left;

    s_vf = filter_bw2_calc(&s_bw2_vf, dvf);
    s_vl = filter_bw2_calc(&s_bw2_vl, dvl);
}

void flow_vel_get(float *vf, float *vl) {
    *vf = s_vf;
    *vl = s_vl;
}
