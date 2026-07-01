#include "turn.h"
#include "core/attitude/attitude.h"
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
    bw2_init(&t.bw2_rate,  fr, TURN_GYRO_BW2_FC);
    bw2_init(&t.bw2_drate, fr, TURN_GYRO_D_ERR_BW2_FC);
    bw2_init(&t.bw2_ang_d, fa, TURN_ANGLE_D_BW2_FC);
}

void trn_sync_params(void) {
    pid_tune(&t.ang,  gcs_param[PID_TURN_ANGLE_KP], gcs_param[PID_TURN_ANGLE_KI], gcs_param[PID_TURN_ANGLE_KD]);
    pid_tune(&t.rate, gcs_param[PID_TURN_GYRO_KP],  gcs_param[PID_TURN_GYRO_KI],  gcs_param[PID_TURN_GYRO_KD]);
    t.ang.param.period  = (int32)gcs_param[PID_TURN_ANGLE_PERIOD];
    t.rate.param.period = (int32)gcs_param[PID_TURN_GYRO_PERIOD];
    float fa = 1000.f/gcs_param[PID_TURN_ANGLE_PERIOD], fr = 1000.f/gcs_param[PID_TURN_GYRO_PERIOD];
    float x1,x2,y1,y2;
    x1=t.bw2_rate.x1; x2=t.bw2_rate.x2; y1=t.bw2_rate.y1; y2=t.bw2_rate.y2;
    bw2_init(&t.bw2_rate, fr, gcs_param[PID_TURN_GYRO_BW2_FC]);
    t.bw2_rate.x1=x1; t.bw2_rate.x2=x2; t.bw2_rate.y1=y1; t.bw2_rate.y2=y2;
    x1=t.bw2_drate.x1; x2=t.bw2_drate.x2; y1=t.bw2_drate.y1; y2=t.bw2_drate.y2;
    bw2_init(&t.bw2_drate, fr, gcs_param[PID_TURN_GYRO_D_ERR_BW2_FC]);
    t.bw2_drate.x1=x1; t.bw2_drate.x2=x2; t.bw2_drate.y1=y1; t.bw2_drate.y2=y2;
    x1=t.bw2_ang_d.x1; x2=t.bw2_ang_d.x2; y1=t.bw2_ang_d.y1; y2=t.bw2_ang_d.y2;
    bw2_init(&t.bw2_ang_d, fa, gcs_param[PID_TURN_ANGLE_D_BW2_FC]);
    t.bw2_ang_d.x1=x1; t.bw2_ang_d.x2=x2; t.bw2_ang_d.y1=y1; t.bw2_ang_d.y2=y2;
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

    if (++ta >= t.ang.param.period || !t.ang.param.period) {
        ta = 0;
        t.fb_ang = att->yaw;
        t.ref_rate = pid_run(&t.ang, t.ref_ang - t.fb_ang,
                             bw2_calc(&t.bw2_ang_d, imu->gyro_z));
    }
    if (++tr >= t.rate.param.period || !t.rate.param.period) {
        tr = 0;
        t.fb_rate = bw2_calc(&t.bw2_rate, imu->gyro_z);
        float err = t.ref_rate - t.fb_rate;
        t.out = pid_run(&t.rate, err,
                        bw2_calc(&t.bw2_drate, err - t.rate.last_error));
    }
}

float trn_out(void) { return t.out; }
void  trn_set(float yaw_rate) { t.ref_rate = yaw_rate; }
void  trn_freeze(void) { pid_freeze(&t.ang); pid_freeze(&t.rate); }
void  trn_thaw(void)  { pid_thaw(&t.ang);  pid_thaw(&t.rate); }
