#include "vert_estimator.h"
#include "core/attitude/attitude.h"
#include "core/filter/filter.h"
#include "hal/tof/hal_tof.h"
#include "utils/phys_const.h"
#include <math.h>
#include <string.h>

#define ZVEL_Y_LIMIT            35.0f
#define ZVEL_LOCK_TIMES         20
#define ZVEL_LOCK_UPDATE_ALPHA  0.8f
#define ZVEL_OFFSET_X           50.0f
#define ZVEL_OFFSET_Y           0.0f
#define ZVEL_OFFSET_Z           0.0f
#define ZVEL_NOISE_VEL          0.01f
#define ZVEL_NOISE_BIAS         0.001f
#define ZVEL_NOISE_TOF          4.0f
#define ZVEL_PERIOD_ACCEL        1
#define ZVEL_PERIOD_TOF          20
#define ZVEL_INIT_P_POS         100.0f
#define ZVEL_INIT_P_VEL         100.0f
#define ZVEL_INIT_P_BIAS        1.0f
#define ZVEL_ACCEL_SCALE        1000.0f
#define ZVEL_PROCESS_NOISE      0.01f
#define ZVEL_TOF_FC             10.0f

typedef struct {
    float pos, vel, bias;
    float p[9];
    float nv, nb, nt;
    uint16 pa, pt;
    float ox, oy, oz;
    filter_bw2_t lpf;
} est_t;

static est_t s;

static void predict(void) {
    imu_data_t  imu = hal_imu_read();
    attitude_t *att = attitude_get();
    float r = att->roll * DEG_TO_RAD_F, p = att->pitch * DEG_TO_RAD_F;
    float cr = cosf(r), sr = sinf(r), cp = cosf(p), sp = sinf(p);

    float dt  = (float)s.pa * LOOP_DT_1KHZ;
    float dt2 = dt * dt;
    float h   = 0.5f * dt2;

    float az = ((-sp * imu.accel_x + sr * cp * imu.accel_y + cr * cp * imu.accel_z) * ZVEL_ACCEL_SCALE) - s.bias;
    s.pos += s.vel * dt + 0.5f * az * dt2;
    s.vel += az * dt;

    float a0 = s.p[0] + dt * s.p[1] - h * s.p[2];
    float a1 = s.p[1] + dt * s.p[4] - h * s.p[5];
    float a2 = s.p[2] + dt * s.p[5] - h * s.p[8];
    float a4 = s.p[4] - dt * s.p[5];
    float a5 = s.p[5] - dt * s.p[8];

    s.p[0] = a0 + dt * a1 - h * a2 + ZVEL_PROCESS_NOISE * s.nv * dt2 * dt2;
    s.p[1] = a1 - dt * a2;
    s.p[2] = a2;
    s.p[3] = s.p[1];
    s.p[4] = a4 - dt * a5 + s.nv * dt;
    s.p[5] = a5;
    s.p[6] = s.p[2];
    s.p[7] = s.p[5];
    s.p[8] += s.nb * dt;
}

static void correct(void) {
    attitude_t *att = attitude_get();
    float r = att->roll * DEG_TO_RAD_F, p = att->pitch * DEG_TO_RAD_F;
    float cr = cosf(r), cp = cosf(p);

    float raw = hal_tof_read().height;
    float z   = raw * cr * cp + s.ox * sinf(p) - s.oy * sinf(r) * cp + s.oz * cr * cp;
    float yr  = z - s.pos;

    static uint16 lock;
    if (fabsf(yr) > ZVEL_Y_LIMIT) lock = ZVEL_LOCK_TIMES;

    float S  = s.p[0] + s.nt;
    float K0 = s.p[0] / S, K1 = s.p[3] / S, K2 = s.p[6] / S;
    float y  = filter_bw2_calc(&s.lpf, z) - s.pos;

    if (lock > 0) { lock--; K0 = ZVEL_LOCK_UPDATE_ALPHA; K1 = 0; K2 = 0; y = yr; }

    s.pos  += K0 * y;  s.vel  += K1 * y;  s.bias += K2 * y;
    s.p[0] -= K0 * s.p[0];  s.p[1] -= K0 * s.p[1];  s.p[2] -= K0 * s.p[2];
    s.p[3] -= K1 * s.p[0];  s.p[4] -= K1 * s.p[1];  s.p[5] -= K1 * s.p[2];
    s.p[6] -= K2 * s.p[0];  s.p[7] -= K2 * s.p[1];  s.p[8] -= K2 * s.p[2];
}

void vert_estimator_init(float nv, float nb, float nt, uint16 pa, uint16 pt) {
    memset(&s, 0, sizeof(s));
    s.p[0] = ZVEL_INIT_P_POS; s.p[4] = ZVEL_INIT_P_VEL; s.p[8] = ZVEL_INIT_P_BIAS;
    s.nv = nv; s.nb = nb; s.nt = nt;
    s.pa = pa ? pa : 1; s.pt = pt;
    s.ox = ZVEL_OFFSET_X; s.oy = ZVEL_OFFSET_Y; s.oz = ZVEL_OFFSET_Z;
    filter_bw2_init(&s.lpf, 1000.0f / (float)s.pt, ZVEL_TOF_FC);
}

void vert_estimator_tick(void) {
    static uint16 na, nt;
    if (++na >= s.pa) { na = 0; predict(); }
    if (++nt >= s.pt) { nt = 0; correct(); }
}

float vert_estimator_velocity(void) { return s.vel; }
float vert_estimator_position(void) { return s.pos; }
