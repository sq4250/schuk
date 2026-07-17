#include "balance.h"
#include "core/attitude/attitude.h"
#include "core/ab_vel/ab_vel.h"
#include "core/trajectory/trajectory.h"
#include "app/bearing/bearing.h"
#include "app/gcs_comm/gcs_comm.h"
#include "config.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

enum { P_RATE=0, P_ANG=1, P_SPD=2, P_POS=3, N_LOOP=4 };

typedef struct {
    pid_t  pid[2][N_LOOP];   /* [P/R][rate/ang/spd/pos] */
    float  ref[2][N_LOOP], fb[2][N_LOOP];
    float  out[2];           /* pitch, roll */
    float  raw_vel[2];       /* 速度原始值, LPF前 (cm/s) */
    float  ff_spd[2];        /* 前馈: 速度 (cm/s) */
    float  ff_ang[2];        /* 前馈: 角度 (°)   */
    filter_bw2_t bw2[2][8];  /* rate, drate, ang_d, spd, dspd, pos_d, pos, ang_ref */
} bal_t;

static bal_t b;

void bal_init(void) {
    static const pid_param_t p_pitch[N_LOOP] = {
        {BAL_GYRO_PID_KP,BAL_GYRO_PID_KI,BAL_GYRO_PID_KD,BAL_GYRO_PERIOD},
        {BAL_ANGLE_PID_KP,BAL_ANGLE_PID_KI,BAL_ANGLE_PID_KD,BAL_ANGLE_PERIOD},
        {BAL_SPEED_PID_KP,BAL_SPEED_PID_KI,BAL_SPEED_PID_KD,BAL_SPEED_PERIOD},
        {BAL_POS_P_KP,BAL_POS_P_KI,BAL_POS_P_KD,BAL_POS_P_PERIOD},
    };
    static const pid_param_t p_roll[N_LOOP] = {
        {BAL_GYRO_PID_KP,BAL_GYRO_PID_KI,BAL_GYRO_PID_KD,BAL_GYRO_PERIOD},
        {BAL_ANGLE_PID_KP,BAL_ANGLE_PID_KI,BAL_ANGLE_PID_KD,BAL_ANGLE_PERIOD},
        {BAL_SPEED_PID_KP,BAL_SPEED_PID_KI,BAL_SPEED_PID_KD,BAL_SPEED_PERIOD},
        {BAL_POS_R_KP,BAL_POS_R_KI,BAL_POS_R_KD,BAL_POS_R_PERIOD},
    };
    pid_init(&b.pid[0][P_RATE], &p_pitch[P_RATE]);
    pid_init(&b.pid[0][P_ANG],  &p_pitch[P_ANG]);
    pid_init(&b.pid[0][P_SPD],  &p_pitch[P_SPD]);
    pid_init(&b.pid[0][P_POS],  &p_pitch[P_POS]);
    pid_init(&b.pid[1][P_RATE], &p_roll[P_RATE]);
    pid_init(&b.pid[1][P_ANG],  &p_roll[P_ANG]);
    pid_init(&b.pid[1][P_SPD],  &p_roll[P_SPD]);
    pid_init(&b.pid[1][P_POS],  &p_roll[P_POS]);

    /* 速度环 I 限幅: P/R 独立 (单位=°) */
    pid_set_i_limit(&b.pid[0][P_SPD], 3.0f);
    pid_set_i_limit(&b.pid[1][P_SPD], 3.0f);

    float fs[4] = {1000.f/BAL_GYRO_PERIOD, 1000.f/BAL_SPEED_PERIOD,
                   1000.f/BAL_POS_P_PERIOD, 1000.f/BAL_ANGLE_PERIOD};
    float fc[8] = {BAL_GYRO_BW2_FC, BAL_GYRO_D_ERR_BW2_FC, BAL_ANGLE_D_BW2_FC,
                   BAL_SPEED_BW2_FC, BAL_SPEED_D_ERR_BW2_FC,
                   BAL_POS_P_D_BW2_FC, BAL_POS_P_BW2_FC, BAL_ANG_REF_BW2_FC};
    float f[8]  = {fs[0],fs[0],fs[0], fs[1],fs[1], fs[2],fs[2], fs[3]};
    for (int i = 0; i < 2; i++)
        for (int j = 0; j < 8; j++)
            filter_bw2_init(&b.bw2[i][j], f[j], fc[j]);
}

void bal_reset(void) {
    for (int i = 0; i < 2; i++)
        for (int j = 0; j < N_LOOP; j++)
            pid_reset(&b.pid[i][j]);
    memset(b.ref, 0, sizeof(b.ref));
    memset(b.fb,  0, sizeof(b.fb));
    b.out[0] = b.out[1] = 0.f;
    /* 只清滤波状态，不动系数 */
    for (int i = 0; i < 2; i++)
        for (int j = 0; j < 8; j++) {
            b.bw2[i][j].x1 = 0.f; b.bw2[i][j].x2 = 0.f;
            b.bw2[i][j].y1 = 0.f; b.bw2[i][j].y2 = 0.f;
        }
}

static inline const float *get_pos(void) {
    static float p[2];
    p[0] = -bearing_pos_pitch();   /* 感知投影原始值, 不经 α-β */
    p[1] =  bearing_pos_roll();
    return p;
}
static inline const float *get_vel(void) {
    static float v[2];
    const drone_world_state_t *ab = ab_vel_get();
    v[0] = -ab->body_vf;  /* TD 速度 (cm/s) */
    v[1] =  ab->body_vl;
    return v;
}

/* ── 车端世界加速度前馈 (task_car 20Hz 写入, bal_loop 1kHz 读取) ── */
static float s_car_ff_n, s_car_ff_w;  /* m/s², world NWU */

void bal_loop(const imu_data_t *imu) {
    static uint16 tick[2][N_LOOP];
    int i;

    /* ── 前馈: 轨迹 NWU → 机体 ── */
    {
        float vn, vw, an, aw;
        traj_get_vel_nw(&vn, &vw);
        traj_get_accel_nw(&an, &aw);
        if (gcs_loop_enable & LOOP_FF) {
            float yr = attitude_get()->yaw * DEG_TO_RAD_F;
            float cy = cosf(yr), sy = sinf(yr);
            float ks = gcs_param[PID_TRAJ_KFF];
            float ka = gcs_param[PID_TRAJ_KFF_ACC] * (57.29578f / 981.0f);
            b.ff_spd[0] = ( vn * cy + vw * sy) * ks;   /* fwd */
            b.ff_spd[1] = (-vn * sy + vw * cy) * ks;   /* left */
            b.ff_ang[0] = ( an * cy + aw * sy) * ka;   /* pitch */
            b.ff_ang[1] = -(-an * sy + aw * cy) * ka;  /* roll */
        } else {
            b.ff_spd[0] = b.ff_spd[1] = 0.f;
            b.ff_ang[0] = b.ff_ang[1] = 0.f;
        }
    }

    /* ── 车端前馈叠加: 世界加速度(m/s²) → 机体 → 角度(°) ── */
    if (gcs_loop_enable & LOOP_FF) {
        float yr = attitude_get()->yaw * DEG_TO_RAD_F;
        float cy = cosf(yr), sy = sinf(yr);
        float ka = gcs_param[PID_TRAJ_KFF_ACC] * (57.29578f / 9.81f);  /* m/s² → ° */
        b.ff_ang[0] += ( s_car_ff_n * cy + s_car_ff_w * sy) * ka;
        b.ff_ang[1] -= (-s_car_ff_n * sy + s_car_ff_w * cy) * ka;
    }

    for (i = 0; i < 2; i++) {
        uint16 spd_en = (i == 0) ? LOOP_BAL_SPD_PITCH : LOOP_BAL_SPD_ROLL;

        /* pos */
        if (++tick[i][P_POS] >= b.pid[i][P_POS].param.period || !b.pid[i][P_POS].param.period) {
            tick[i][P_POS] = 0;
            uint16 pos_en = (i == 0) ? LOOP_BAL_POS_PITCH : LOOP_BAL_POS_ROLL;
            if (gcs_loop_enable & pos_en) {
                const float *wp = get_pos();
                b.fb[i][P_POS] = filter_bw2_calc(&b.bw2[i][6], wp[i]);
                float err = b.ref[i][P_POS] - b.fb[i][P_POS];
                float raw = err - b.pid[i][P_POS].last_error;
                float out = pid_run(&b.pid[i][P_POS], err,
                                   filter_bw2_calc(&b.bw2[i][5], raw));
                if (gcs_loop_enable & spd_en) {
                    float lim = gcs_param[PID_BAL_POS_SPD_LIMIT];
                    if (lim > 0.f) {
                        if (out >  lim) out =  lim;
                        if (out < -lim) out = -lim;
                    }
                    b.ref[i][P_SPD] = out + b.ff_spd[i];
                }
            } else {
                pid_freeze(&b.pid[i][P_POS]);
            }
        }

        /* spd */
        if (++tick[i][P_SPD] >= b.pid[i][P_SPD].param.period || !b.pid[i][P_SPD].param.period) {
            tick[i][P_SPD] = 0;
            if (gcs_loop_enable & spd_en) {
                b.raw_vel[i] = get_vel()[i];
                b.fb[i][P_SPD] = filter_bw2_calc(&b.bw2[i][3], b.raw_vel[i]);
                float err = b.ref[i][P_SPD] - b.fb[i][P_SPD];
                float raw = err - b.pid[i][P_SPD].last_error;
                b.ref[i][P_ANG] = pid_run(&b.pid[i][P_SPD], err,
                                           filter_bw2_calc(&b.bw2[i][4], raw))
                                + b.ff_ang[i];
                float lim = gcs_param[PID_BAL_SPEED_LIMIT];
                float u = b.ref[i][P_ANG];
                if (b.ref[i][P_ANG] >  lim) b.ref[i][P_ANG] =  lim;
                if (b.ref[i][P_ANG] < -lim) b.ref[i][P_ANG] = -lim;
                if (b.ref[i][P_ANG] != u) pid_freeze(&b.pid[i][P_SPD]);
                else                      pid_thaw(&b.pid[i][P_SPD]);
            } else {
                pid_freeze(&b.pid[i][P_SPD]);
                b.ref[i][P_ANG] = b.ff_ang[i];
            }
        }
    }

    /* ang + rate */
    attitude_t *att = attitude_get();
    float gyro[2] = {imu->gyro_y, imu->gyro_x}; /* pitch, roll */
    float ang[2]  = {att->pitch, att->roll};

    for (i = 0; i < 2; i++) {
        if (++tick[i][P_ANG] >= b.pid[i][P_ANG].param.period || !b.pid[i][P_ANG].param.period) {
            tick[i][P_ANG] = 0;
            if (gcs_loop_enable & LOOP_BAL_ANG) {
            b.fb[i][P_ANG] = ang[i];
            float ang_ref = filter_bw2_calc(&b.bw2[i][7], b.ref[i][P_ANG]);  /* 滤角度参考 */
            float err = ang_ref - b.fb[i][P_ANG];
            float raw = err - b.pid[i][P_ANG].last_error;
            b.ref[i][P_RATE] = pid_run(&b.pid[i][P_ANG], err,
                                       filter_bw2_calc(&b.bw2[i][2], raw));
            /* ANG → RATE 限幅 */
            {
                float lim = gcs_param[PID_BAL_ANG_RATE_LIMIT];
                float u = b.ref[i][P_RATE];
                if (lim > 0.f) {
                    if (u >  lim) u =  lim;
                    if (u < -lim) u = -lim;
                }
                if (u != b.ref[i][P_RATE]) {
                    b.ref[i][P_RATE] = u;
                    pid_freeze(&b.pid[i][P_ANG]);
                } else {
                    pid_thaw(&b.pid[i][P_ANG]);
                }
            }
            } else {
                pid_freeze(&b.pid[i][P_ANG]);
                b.ref[i][P_RATE] = 0.f;
            }
        }
        if (++tick[i][P_RATE] >= b.pid[i][P_RATE].param.period || !b.pid[i][P_RATE].param.period) {
            tick[i][P_RATE] = 0;
            if (gcs_loop_enable & LOOP_BAL_RATE) {
            b.fb[i][P_RATE] = filter_bw2_calc(&b.bw2[i][0], gyro[i]);
            float err = b.ref[i][P_RATE] - b.fb[i][P_RATE];
            float raw = err - b.pid[i][P_RATE].last_error;
            b.out[i] = pid_run(&b.pid[i][P_RATE], err,
                               filter_bw2_calc(&b.bw2[i][1], raw));
            /* RATE → 占空比限幅 */
            {
                float lim = gcs_param[PID_BAL_RATE_DUTY_LIMIT];
                if (lim > 0.f) {
                    if (b.out[i] >  lim) b.out[i] =  lim;
                    if (b.out[i] < -lim) b.out[i] = -lim;
                }
            }
            } else {
                pid_freeze(&b.pid[i][P_RATE]);
                b.out[i] = 0.f;
            }
        }
    }
}

float bal_pitch(void) { return b.out[0]; }
float bal_roll(void)  { return b.out[1]; }

void bal_sync_params(void) {
    /* 统一行为: 更新参数 + 全部 reset */
    #define TUNE(pid, kp_id, ki_id, kd_id, per_id) do {     \
        pid_tune((pid), gcs_param[kp_id], gcs_param[ki_id], gcs_param[kd_id]); \
        (pid)->param.period = (int32)gcs_param[per_id];      \
    } while(0)

    TUNE(&b.pid[0][0], PID_BAL_GYRO_KP,  PID_BAL_GYRO_KI,  PID_BAL_GYRO_KD,  PID_BAL_GYRO_PERIOD);
    TUNE(&b.pid[0][1], PID_BAL_ANGLE_KP, PID_BAL_ANGLE_KI, PID_BAL_ANGLE_KD, PID_BAL_ANGLE_PERIOD);
    TUNE(&b.pid[0][2], PID_BAL_SPEED_KP, PID_BAL_SPEED_KI, PID_BAL_SPEED_KD, PID_BAL_SPEED_PERIOD);
    TUNE(&b.pid[0][3], PID_BAL_POS_P_KP, PID_BAL_POS_P_KI, PID_BAL_POS_P_KD, PID_BAL_POS_P_PERIOD);
    TUNE(&b.pid[1][0], PID_BAL_GYRO_KP,  PID_BAL_GYRO_KI,  PID_BAL_GYRO_KD,  PID_BAL_GYRO_PERIOD);
    TUNE(&b.pid[1][1], PID_BAL_ANGLE_KP, PID_BAL_ANGLE_KI, PID_BAL_ANGLE_KD, PID_BAL_ANGLE_PERIOD);
    TUNE(&b.pid[1][2], PID_BAL_SPEED_R_KP, PID_BAL_SPEED_R_KI, PID_BAL_SPEED_R_KD, PID_BAL_SPEED_R_PERIOD);
    TUNE(&b.pid[1][3], PID_BAL_POS_R_KP, PID_BAL_POS_R_KI, PID_BAL_POS_R_KD, PID_BAL_POS_R_PERIOD);
    #undef TUNE

    /* 速度环 I 限幅 — P/R 独立 */
    pid_set_i_limit(&b.pid[0][P_SPD], gcs_param[PID_BAL_SPEED_I_LIMIT]);
    pid_set_i_limit(&b.pid[1][P_SPD], gcs_param[PID_BAL_SPEED_R_I_LIMIT]);

    float fs[4] = {1000.f/gcs_param[PID_BAL_GYRO_PERIOD], 1000.f/gcs_param[PID_BAL_SPEED_PERIOD],
                   1000.f/gcs_param[PID_BAL_POS_P_PERIOD], 1000.f/gcs_param[PID_BAL_ANGLE_PERIOD]};
    /* pitch 轴 BW2 */
    float fc_p[8] = {gcs_param[PID_BAL_GYRO_BW2_FC],  gcs_param[PID_BAL_GYRO_D_ERR_BW2_FC], gcs_param[PID_BAL_ANGLE_D_BW2_FC],
                     gcs_param[PID_BAL_SPEED_BW2_FC],  gcs_param[PID_BAL_SPEED_D_ERR_BW2_FC],
                     gcs_param[PID_BAL_POS_P_D_BW2_FC],gcs_param[PID_BAL_POS_P_BW2_FC],
                     gcs_param[PID_BAL_ANG_REF_BW2_FC]};
    /* roll 轴 BW2 (速度环独立 fc) */
    float fc_r[8] = {gcs_param[PID_BAL_GYRO_BW2_FC],  gcs_param[PID_BAL_GYRO_D_ERR_BW2_FC], gcs_param[PID_BAL_ANGLE_D_BW2_FC],
                     gcs_param[PID_BAL_SPEED_R_BW2_FC],gcs_param[PID_BAL_SPEED_R_D_ERR_BW2_FC],
                     gcs_param[PID_BAL_POS_R_D_BW2_FC],gcs_param[PID_BAL_POS_R_BW2_FC],
                     gcs_param[PID_BAL_ANG_REF_BW2_FC]};
    float f[8] = {fs[0],fs[0],fs[0], fs[1],fs[1], fs[2],fs[2], fs[3]};
    for (int j = 0; j < 8; j++) filter_bw2_init(&b.bw2[0][j], f[j], fc_p[j]);
    for (int j = 0; j < 8; j++) filter_bw2_init(&b.bw2[1][j], f[j], fc_r[j]);
}

void bal_set(float pitch_deg, float roll_deg) {
    if (gcs_loop_enable & LOOP_BAL_SPD) {
        b.ref[0][P_SPD] = pitch_deg;
        b.ref[1][P_SPD] = roll_deg;
    } else {
        b.ref[0][P_ANG] = pitch_deg;
        b.ref[1][P_ANG] = roll_deg;
    }
}

void bal_set_spd(float fwd_spd, float left_spd) {
    b.ref[0][P_SPD] = fwd_spd;
    b.ref[1][P_SPD] = left_spd;
}

void bal_set_pos(float fwd_cm, float left_cm) {
    b.ref[0][P_POS] = fwd_cm;
    b.ref[1][P_POS] = left_cm;
}

void bal_add_spd_ff(float fwd, float left) {
    b.ref[0][P_SPD] += fwd;
    b.ref[1][P_SPD] += left;
}

void bal_add_ang_ff(float pitch_deg, float roll_deg) {
    b.ref[0][P_ANG] += pitch_deg;
    b.ref[1][P_ANG] += roll_deg;
}

void bal_set_car_ff(float a_n, float a_w) {
    s_car_ff_n = a_n;
    s_car_ff_w = a_w;
}

void bal_freeze(void) {
    for (int i = 0; i < 2; i++)
        for (int j = 0; j < N_LOOP; j++)
            pid_freeze(&b.pid[i][j]);
}
void bal_thaw(void) {
    for (int i = 0; i < 2; i++)
        for (int j = 0; j < N_LOOP; j++)
            pid_thaw(&b.pid[i][j]);
}

void bal_get_dbg(bal_dbg_t *d) {
    d->rate_kp   = b.pid[1][P_RATE].param.kp;
    d->rate_ki   = b.pid[1][P_RATE].param.ki;
    d->rate_kd   = b.pid[1][P_RATE].param.kd;
    d->angle_kp  = b.pid[1][P_ANG].param.kp;
    d->pos_ref   = b.ref[1][P_POS];
    d->pos_fb    = b.fb[1][P_POS];
    d->spd_ref   = b.ref[1][P_SPD];
    d->spd_fb    = b.fb[1][P_SPD];
    d->spd_p     = b.pid[1][P_SPD].p_out;
    d->spd_i     = b.pid[1][P_SPD].i_out;
    d->spd_d     = b.pid[1][P_SPD].d_out;
    d->spd_raw   = b.raw_vel[1];
    d->ff_spd    = b.ff_spd[1];
    d->ff_ang    = b.ff_ang[1];
    d->angle_ref = b.ref[1][P_ANG];
    d->angle_fb  = b.fb[1][P_ANG];
    d->rate_ref  = b.ref[1][P_RATE];
    d->gyro_p    = b.fb[1][P_RATE];
    d->out_p     = b.out[1];
    d->out_r     = b.out[0];
}

/* BAL,pos_p_ref,pos_p_fb,pos_r_ref,pos_r_fb, spd_p_ref,spd_p_fb,spd_r_ref,spd_r_fb, ang_p_ref,ang_p_fb,ang_r_ref,ang_r_fb, rate_ref,rate_fb */
void bal_print_csv(const attitude_t *att, const float gyro[2]) {
    printf("%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f\r\n",
           (double)b.ref[0][P_POS], (double)b.fb[0][P_POS],
           (double)b.ref[1][P_POS], (double)b.fb[1][P_POS],
           (double)b.ref[0][P_SPD], (double)b.fb[0][P_SPD],
           (double)b.ref[1][P_SPD], (double)b.fb[1][P_SPD],
           (double)b.ref[0][P_ANG], (double)att->pitch,
           (double)b.ref[1][P_ANG], (double)att->roll,
           (double)b.ref[0][P_RATE], (double)gyro[1]);  /* rate_ref=pitch, gyro_fb=pitch */
}
