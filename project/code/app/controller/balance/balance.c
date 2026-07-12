#include "balance.h"
#include "core/attitude/attitude.h"
#include "core/ab_vel/ab_vel.h"
#include "app/bearing/bearing.h"
#include "app/gcs_comm/gcs_comm.h"
#include "config.h"
#include <string.h>

enum { P_RATE=0, P_ANG=1, P_SPD=2, P_POS=3, N_LOOP=4 };

typedef struct {
    pid_t  pid[2][N_LOOP];   /* [P/R][rate/ang/spd/pos] */
    float  ref[2][N_LOOP], fb[2][N_LOOP];
    float  out[2];           /* pitch, roll */
    filter_bw2_t bw2[2][7];  /* rate, drate, ang_d, spd, dspd, pos_d, pos per axis */
} bal_t;

static bal_t b;

void bal_init(void) {
    static const pid_param_t p[N_LOOP] = {
        {BAL_GYRO_PID_KP,BAL_GYRO_PID_KI,BAL_GYRO_PID_KD,BAL_GYRO_PERIOD},
        {BAL_ANGLE_PID_KP,BAL_ANGLE_PID_KI,BAL_ANGLE_PID_KD,BAL_ANGLE_PERIOD},
        {BAL_SPEED_PID_KP,BAL_SPEED_PID_KI,BAL_SPEED_PID_KD,BAL_SPEED_PERIOD},
        {BAL_POS_PID_KP,BAL_POS_PID_KI,BAL_POS_PID_KD,BAL_POS_PERIOD},
    };
    for (int i = 0; i < 2; i++)
        for (int j = 0; j < N_LOOP; j++)
            pid_init(&b.pid[i][j], &p[j]);

    float fs[3] = {1000.f/BAL_GYRO_PERIOD, 1000.f/BAL_SPEED_PERIOD, 1000.f/BAL_POS_PERIOD};
    float fc[7] = {BAL_GYRO_BW2_FC, BAL_GYRO_D_ERR_BW2_FC, BAL_ANGLE_D_BW2_FC,
                   BAL_SPEED_BW2_FC, BAL_SPEED_D_ERR_BW2_FC,
                   BAL_POS_D_BW2_FC, BAL_POS_BW2_FC};
    float f[7] = {fs[0],fs[0],fs[0], fs[1],fs[1], fs[2], fs[2]}; /* FS per filter */
    for (int i = 0; i < 2; i++)
        for (int j = 0; j < 7; j++)
            bw2_init(&b.bw2[i][j], f[j], fc[j]);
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
        for (int j = 0; j < 7; j++) {
            b.bw2[i][j].x1 = 0.f; b.bw2[i][j].x2 = 0.f;
            b.bw2[i][j].y1 = 0.f; b.bw2[i][j].y2 = 0.f;
        }
}

static inline const float *get_pos(void) {
    static float p[2];
    const drone_world_state_t *ab = ab_vel_get();
    p[0] = -ab->body_fwd; p[1] = ab->body_left;
    return p;
}
static inline const float *get_vel(void) {
    static float v[2];
    const drone_world_state_t *ab = ab_vel_get();
    v[0] = -ab->body_vf; v[1] = ab->body_vl;
    return v;
}

void bal_loop(const imu_data_t *imu) {
    static uint16 tick[2][N_LOOP];
    int i;

    for (i = 0; i < 2; i++) {
        /* pos */
        if (++tick[i][P_POS] >= b.pid[i][P_POS].param.period || !b.pid[i][P_POS].param.period) {
            tick[i][P_POS] = 0;
            if (gcs_loop_enable & LOOP_BAL_POS) {
            const float *wp = get_pos();
            b.fb[i][P_POS] = bw2_calc(&b.bw2[i][6], wp[i]);
            float err = b.ref[i][P_POS] - b.fb[i][P_POS];
            float raw = err - b.pid[i][P_POS].last_error;
            b.ref[i][P_SPD] = pid_run(&b.pid[i][P_POS], err,
                                      bw2_calc(&b.bw2[i][5], raw));
            } else {
                pid_freeze(&b.pid[i][P_POS]);
            }
        }
        /* spd */
        if (++tick[i][P_SPD] >= b.pid[i][P_SPD].param.period || !b.pid[i][P_SPD].param.period) {
            tick[i][P_SPD] = 0;
            if (gcs_loop_enable & LOOP_BAL_SPD) {
            b.fb[i][P_SPD] = bw2_calc(&b.bw2[i][3], get_vel()[i]);
            float err = b.ref[i][P_SPD] - b.fb[i][P_SPD];
            float raw = err - b.pid[i][P_SPD].last_error;
            b.ref[i][P_ANG] = pid_run(&b.pid[i][P_SPD], err,
                                      bw2_calc(&b.bw2[i][4], raw));
            float lim = gcs_param[PID_BAL_SPEED_LIMIT];
            float u = b.ref[i][P_ANG];
            if (b.ref[i][P_ANG] >  lim) b.ref[i][P_ANG] =  lim;
            if (b.ref[i][P_ANG] < -lim) b.ref[i][P_ANG] = -lim;
            if (b.ref[i][P_ANG] != u) pid_freeze(&b.pid[i][P_SPD]);
            else                      pid_thaw(&b.pid[i][P_SPD]);
            if (i == 0) {
                // printf("%.1f,%.1f,%.1f\r\n",
                //     (double)get_pos()[0], (double)get_vel()[0],
                //     (double)b.fb[0][P_SPD]);
            }
            } else {
                pid_freeze(&b.pid[i][P_SPD]);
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
            float err = b.ref[i][P_ANG] - b.fb[i][P_ANG];
            float raw = err - b.pid[i][P_ANG].last_error;
            b.ref[i][P_RATE] = pid_run(&b.pid[i][P_ANG], err,
                                       bw2_calc(&b.bw2[i][2], raw));
            } else {
                pid_freeze(&b.pid[i][P_ANG]);
                b.ref[i][P_RATE] = 0.f;
            }
        }
        if (++tick[i][P_RATE] >= b.pid[i][P_RATE].param.period || !b.pid[i][P_RATE].param.period) {
            tick[i][P_RATE] = 0;
            if (gcs_loop_enable & LOOP_BAL_RATE) {
            b.fb[i][P_RATE] = bw2_calc(&b.bw2[i][0], gyro[i]);
            float err = b.ref[i][P_RATE] - b.fb[i][P_RATE];
            float raw = err - b.pid[i][P_RATE].last_error;
            b.out[i] = pid_run(&b.pid[i][P_RATE], err,
                               bw2_calc(&b.bw2[i][1], raw));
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

    for (int i = 0; i < 2; i++) {
        TUNE(&b.pid[i][0], PID_BAL_GYRO_KP,  PID_BAL_GYRO_KI,  PID_BAL_GYRO_KD,  PID_BAL_GYRO_PERIOD);
        TUNE(&b.pid[i][1], PID_BAL_ANGLE_KP, PID_BAL_ANGLE_KI, PID_BAL_ANGLE_KD, PID_BAL_ANGLE_PERIOD);
        TUNE(&b.pid[i][2], PID_BAL_SPEED_KP, PID_BAL_SPEED_KI, PID_BAL_SPEED_KD, PID_BAL_SPEED_PERIOD);
        TUNE(&b.pid[i][3], PID_BAL_POS_KP,   PID_BAL_POS_KI,   PID_BAL_POS_KD,   PID_BAL_POS_PERIOD);
    }
    #undef TUNE

    float fs[3] = {1000.f/gcs_param[PID_BAL_GYRO_PERIOD], 1000.f/gcs_param[PID_BAL_SPEED_PERIOD], 1000.f/gcs_param[PID_BAL_POS_PERIOD]};
    float fc[7] = {gcs_param[PID_BAL_GYRO_BW2_FC],  gcs_param[PID_BAL_GYRO_D_ERR_BW2_FC], gcs_param[PID_BAL_ANGLE_D_BW2_FC],
                   gcs_param[PID_BAL_SPEED_BW2_FC],  gcs_param[PID_BAL_SPEED_D_ERR_BW2_FC],
                   gcs_param[PID_BAL_POS_D_BW2_FC],  gcs_param[PID_BAL_POS_BW2_FC]};
    float f[7] = {fs[0],fs[0],fs[0], fs[1],fs[1], fs[2], fs[2]};
    for (int i = 0; i < 2; i++)
        for (int j = 0; j < 7; j++)
            bw2_init(&b.bw2[i][j], f[j], fc[j]);
}

void bal_set(float pitch_deg, float roll_deg) {
    /*
     * 遥控杆量是角度/速度指令, 绝不写位置参考.
     * 位置环自己保持 (ref=0 即定点悬停).
     *
     * 路由:
     *   速度环开 → 写速度参考 (摇杆角度 → 目标速度 cm/s)
     *   速度环关 → 写角度参考 (摇杆角度 → 目标姿态 °)
     */
    if (gcs_loop_enable & LOOP_BAL_SPD) {
        b.ref[0][P_SPD] = pitch_deg;
        b.ref[1][P_SPD] = roll_deg;
    } else {
        b.ref[0][P_ANG] = pitch_deg;
        b.ref[1][P_ANG] = roll_deg;
    }
}

void bal_set_spd(float fwd_spd, float left_spd) {
    b.ref[0][P_SPD] = fwd_spd;   /* pitch→fwd (注意 fwd=负pitch) */
    b.ref[1][P_SPD] = left_spd;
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
    d->rate_kp  = b.pid[0][P_RATE].param.kp;
    d->rate_ki  = b.pid[0][P_RATE].param.ki;
    d->rate_kd  = b.pid[0][P_RATE].param.kd;
    d->angle_kp = b.pid[0][P_ANG].param.kp;
    d->angle_ref = b.ref[0][P_ANG];
    d->angle_fb  = b.fb[0][P_ANG];
    d->rate_ref  = b.ref[0][P_RATE];
    d->gyro_p  = b.fb[0][P_RATE];
    d->gyro_r  = b.fb[1][P_RATE];
    d->spd_ref = b.ref[0][P_SPD];
    d->spd_fb  = b.fb[0][P_SPD];
    d->out_p   = b.out[0];
    d->out_r   = b.out[1];
    d->rate_out = b.out[0];
}
