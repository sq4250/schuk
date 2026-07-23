#include "attitude.h"
#include "zf_driver_delay.h"
#include "app/est/attitude/mahony.h"
#include "yaw.h"
#include "core/filter/filter.h"
#include "config.h"
#include "utils/phys_const.h"
#include <math.h>
#include <string.h>

/* ═══════════════════════════════════════════════════════════════
 *  attitude — 3D 姿态聚合
 *
 *  roll/pitch:  Mahony 互补滤波
 *  yaw:         yaw.c (2态 Kalman)
 *
 *  attitude_t 是聚合结果, 统一对外接口
 * ═══════════════════════════════════════════════════════════════ */

static attitude_t   s_att;
static mahony_t    s_mahony;
static uint8        s_hw_quat;
static filter_bw2_t s_acc_lpf[3];
static float        s_gyro_bias[3];    /* deg/s */

static void acc_to_quat(float ax, float ay, float az, float q[4])
{
    float r = atan2f(-ay, az);
    float p = atan2f(ax, sqrtf(ay*ay + az*az));
    float cr = cosf(0.5f*r), sr = sinf(0.5f*r);
    float cp = cosf(0.5f*p), sp = sinf(0.5f*p);
    q[0] = cr*cp; q[1] = sr*cp; q[2] = cr*sp; q[3] = -sr*sp;
}

void attitude_init(void)
{
    s_att.q[0] = 1.0f;
    s_hw_quat = hal_imu_has_quat();

    yaw_est_init();

    if (s_hw_quat) return;

    /* 陀螺零偏 (500ms 采样) */
    imu_data_t imu = {0};
    float sum_gx = 0, sum_gy = 0, sum_gz = 0;
    int   n = 0;
    for (int i = 0; i < 100; i++) {
        imu = hal_imu_read();
        if (imu.ok) {
            sum_gx += imu.gyro_x; sum_gy += imu.gyro_y; sum_gz += imu.gyro_z;
            n++;
        }
        system_delay_ms(5);
    }
    if (n > 0) {
        s_gyro_bias[0] = sum_gx / (float)n;
        s_gyro_bias[1] = sum_gy / (float)n;
        s_gyro_bias[2] = sum_gz / (float)n;
    }

    if (imu.ok)
        acc_to_quat(imu.accel_x, imu.accel_y, imu.accel_z, s_att.q);

    mahony_init(&s_mahony, ATT_KP, ATT_KI);
    memcpy(s_mahony.q, s_att.q, sizeof(s_att.q));
    memcpy(s_mahony.bias, s_gyro_bias, sizeof(s_gyro_bias));

    if (imu.ok) {
        float ia[3] = { imu.accel_x, imu.accel_y, imu.accel_z };
        for (int i = 0; i < 3; i++) {
            filter_bw2_init(&s_acc_lpf[i], 1000.0f, ATT_ACC_FC);
            s_acc_lpf[i].x1 = s_acc_lpf[i].x2 = ia[i];
            s_acc_lpf[i].y1 = s_acc_lpf[i].y2 = ia[i];
        }
    } else {
        for (int i = 0; i < 3; i++)
            filter_bw2_init(&s_acc_lpf[i], 1000.0f, ATT_ACC_FC);
    }
}

/* ── Mahony roll/pitch ── */

void attitude_update(const imu_data_t *imu)
{
    if (s_hw_quat) {
        quat_t q;
        if (hal_imu_read_quat(&q)) {
            s_att.q[0] = q.w; s_att.q[1] = q.x;
            s_att.q[2] = q.y; s_att.q[3] = q.z;
        }
        return;
    }

    if (!imu || !imu->ok) return;

    float ax = filter_bw2_calc(&s_acc_lpf[0], imu->accel_x);
    float ay = filter_bw2_calc(&s_acc_lpf[1], imu->accel_y);
    float az = filter_bw2_calc(&s_acc_lpf[2], imu->accel_z);

    float gx = (imu->gyro_x - s_gyro_bias[0]) * DEG_TO_RAD_F;
    float gy = (imu->gyro_y - s_gyro_bias[1]) * DEG_TO_RAD_F;
    float gz = (imu->gyro_z - s_gyro_bias[2]) * DEG_TO_RAD_F;

    mahony_update(&s_mahony, gx, gy, gz, ax, ay, az, LOOP_DT_1KHZ);

    memcpy(s_att.q, s_mahony.q, sizeof(s_att.q));
    s_att.roll_rad  = s_mahony.roll_rad;
    s_att.pitch_rad = s_mahony.pitch_rad;
}

/* ── yaw — 委托给 yaw.c ── */

void attitude_yaw_predict(const imu_data_t *imu) { yaw_est_predict(imu); }
void attitude_yaw_correct(float yaw_obs_rad)     { yaw_est_correct(yaw_obs_rad); }

float attitude_yaw_get_rad(void)  { return yaw_est_get(); }

attitude_t *attitude_get(void)    { return &s_att; }

void attitude_get_gyro_bias(float *bx, float *by, float *bz)
{
    *bx = s_gyro_bias[0];
    *by = s_gyro_bias[1];
    *bz = s_gyro_bias[2];
}
