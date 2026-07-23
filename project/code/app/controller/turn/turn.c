#include "turn.h"
#include "app/est/attitude/attitude.h"
#include "app/gcs_comm/gcs_comm.h"
#include "config.h"
#include <string.h>

typedef struct {
    pid_t ang, rate;
    float ref_ang, ref_rate, fb_ang, fb_rate, out;
    filter_bw2_t bw2_rate, bw2_drate, bw2_ang_d;
} trn_t;

static trn_t t;

void trn_init(void) {
    static const pid_param_t ap = {TURN_ANGLE_PID_KP,TURN_ANGLE_PID_KI,TURN_ANGLE_PID_KD,TURN_ANGLE_PERIOD};
    static const pid_param_t rp = {TURN_GYRO_PID_KP,TURN_GYRO_PID_KI,TURN_GYRO_PID_KD,TURN_GYRO_PERIOD};
    pid_init(&t.ang, &ap); pid_init(&t.rate, &rp);
    float fa = 1000.f/TURN_ANGLE_PERIOD, fr = 1000.f/TURN_GYRO_PERIOD;
    filter_bw2_init(&t.bw2_rate,  fr, TURN_GYRO_BW2_FC);
    filter_bw2_init(&t.bw2_drate, fr, TURN_GYRO_D_ERR_BW2_FC);
    filter_bw2_init(&t.bw2_ang_d, fa, TURN_ANGLE_D_BW2_FC);
}

void trn_sync_params(void) {
    #define TUNE(pid, kp_id, ki_id, kd_id, per_id) do {     \
        pid_tune((pid), gcs_param[kp_id], gcs_param[ki_id], gcs_param[kd_id]); \
        (pid)->param.period = (int32)gcs_param[per_id];      \
    } while(0)

    TUNE(&t.ang,  PID_TURN_ANGLE_KP, PID_TURN_ANGLE_KI, PID_TURN_ANGLE_KD, PID_TURN_ANGLE_PERIOD);
    TUNE(&t.rate, PID_TURN_GYRO_KP,  PID_TURN_GYRO_KI,  PID_TURN_GYRO_KD,  PID_TURN_GYRO_PERIOD);
    #undef TUNE

    float fa = 1000.f/gcs_param[PID_TURN_ANGLE_PERIOD], fr = 1000.f/gcs_param[PID_TURN_GYRO_PERIOD];
    filter_bw2_init(&t.bw2_rate,  fr, gcs_param[PID_TURN_GYRO_BW2_FC]);
    filter_bw2_init(&t.bw2_drate, fr, gcs_param[PID_TURN_GYRO_D_ERR_BW2_FC]);
    filter_bw2_init(&t.bw2_ang_d, fa, gcs_param[PID_TURN_ANGLE_D_BW2_FC]);
}

void trn_reset(void) {
    pid_reset(&t.ang); pid_reset(&t.rate);
    t.bw2_rate.x1 = t.bw2_rate.x2 = t.bw2_rate.y1 = t.bw2_rate.y2 = 0.f;
    t.bw2_drate.x1 = t.bw2_drate.x2 = t.bw2_drate.y1 = t.bw2_drate.y2 = 0.f;
    t.bw2_ang_d.x1 = t.bw2_ang_d.x2 = t.bw2_ang_d.y1 = t.bw2_ang_d.y2 = 0.f;
    t.ref_ang = 0.f; t.ref_rate = 0.f; t.fb_ang = 0.f; t.fb_rate = 0.f; t.out = 0.f;
}

void trn_loop(const imu_data_t *imu) {
    static uint16 ta, tr;
    attitude_t *att = attitude_get();
    float gyro_z = -imu->gyro_z;   /* 机体转向极性 */

    if (++ta >= t.ang.param.period || !t.ang.param.period) {
        ta = 0;
        if (gcs_loop_enable & LOOP_TRN_ANG) {
        t.fb_ang = att->yaw_rad * RAD_TO_DEG_F;  /* rad→deg, PID对标 */
        t.ref_rate = pid_run(&t.ang, t.ref_ang - t.fb_ang,
                             filter_bw2_calc(&t.bw2_ang_d, gyro_z));
        } else {
            pid_freeze(&t.ang);
        }
    }
    if (++tr >= t.rate.param.period || !t.rate.param.period) {
        tr = 0;
        if (gcs_loop_enable & LOOP_TRN_RATE) {
        t.fb_rate = filter_bw2_calc(&t.bw2_rate, gyro_z);
        float err = t.ref_rate - t.fb_rate;
        t.out = pid_run(&t.rate, err,
                        filter_bw2_calc(&t.bw2_drate, err - t.rate.last_error));
        } else {
            pid_freeze(&t.rate);
            t.out = 0.f;
        }
    }
}

float trn_out(void) { return t.out; }
void  trn_set(float yaw_rate_dps) { t.ref_rate = yaw_rate_dps; }  /* deg/s */
void  trn_freeze(void) { pid_freeze(&t.ang); pid_freeze(&t.rate); }
void  trn_thaw(void)  { pid_thaw(&t.ang);  pid_thaw(&t.rate); }
