#include "test.h"
#include "hal/motor/hal_motor.h"
#include "hal/imu/hal_imu.h"
#include "core/attitude/attitude.h"
#include "core/vert_estimator/vert_estimator.h"
#include "core/ab_vel/ab_vel.h"
#include "app/controller/balance/balance.h"
#include "app/gcs_comm/gcs_comm.h"

/* 电机序号: mixer 定义 FL=3, FR=0, BR=1, BL=2 */
static const uint8 s_order[4] = {3,0,1,2};

static uint8  s_type;
static uint8  s_step;
static uint16 s_timer;

/* ═══════════════════════════════════════════════════════
 *  速度环梯形波测试 (trapezoidal velocity profile)
 *
 *  速度剖面:
 *    +Vmax ─┐         ┌─────────┐         ┌──
 *           │         │         │         │
 *     0   ─┼─────────┼─────────┼─────────┼──
 *           │   ╱                  ╲      │
 *    -Vmax ─┘ ╱                    ╲     ─┘
 *        RAMP_UP  CRUISE  RAMP_DOWN  CRUISE  ...
 *
 *  物理约束: 水平加速度 a = g·tan(θ)
 *    SPD_TRAP_A=150 → θ≈8.7° (温和, 初次测试)
 *    SPD_TRAP_A=250 → θ≈14.3° (中等)
 *    SPD_TRAP_A=450 → θ≈24.7° (激进, 注意高度)
 *
 *  操作: GCS 开 LOOP_BAL_SPD, 关 LOOP_BAL_POS
 *        PID_BAL_SPEED_LIMIT ≥ 15° (速度→角度限幅)
 * ═══════════════════════════════════════════════════════ */
/* 梯形波参数: 范围≈VMAX*(CRUISE_MS/1000+VMAX/ACCEL) cm */
#define SPD_TRAP_VMAX      8.0f    /* 最大速度 cm/s */
#define SPD_TRAP_ACCEL     30.0f   /* 加速度 cm/s² (≈1.8°倾角) */
#define SPD_TRAP_CRUISE_MS 200     /* 匀速段持续时间 ms → 范围≈3cm */
#define SPD_TRAP_AXIS      1       /* 0=前向(fwd), 1=左向(left) */

/* 梯形波状态机 */
enum { TRAP_RAMP_UP=0, TRAP_CRUISE_FWD, TRAP_RAMP_DOWN, TRAP_CRUISE_REV };

static uint8  s_trap_phase;
static uint16 s_trap_timer;
static float  s_trap_spd;

void test_init(void) {
    s_type = TEST_COUNT;
    s_step = 0;
    s_timer = 0;
    s_trap_phase = TRAP_RAMP_UP;
    s_trap_timer = 0;
    s_trap_spd   = 0.0f;
}

void test_start(uint8 type) {
    if (s_type != TEST_COUNT) return;
    if (type >= TEST_COUNT) return;
    s_type       = type;
    s_step       = 0;
    s_timer      = 0;
    s_trap_phase = TRAP_RAMP_UP;
    s_trap_timer = 0;
    s_trap_spd   = 0.0f;
}

void test_stop(void) {
    if (s_type == TEST_SPD_STEP) {
        bal_set_spd(0.0f, 0.0f);  /* 清零速度参考 */
    }
    s_type = TEST_COUNT;
    hal_motor_set_all(0,0,0,0);
}

bool test_active(void) { return s_type != TEST_COUNT; }

static void motor_tick(uint8 all) {
    float duty = gcs_param[PID_HOVER_DUTY];
    if (duty < 0.03f) duty = 0.15f;

    float mtr[4] = {0};
    if (all) {
        if (s_timer < 50) mtr[0] = mtr[1] = mtr[2] = mtr[3] = duty;
    } else {
        if (s_timer < 50) mtr[s_order[s_step]] = duty;
    }
    s_timer++;
    if (s_timer >= 75) { s_timer = 0; s_step++; if (s_step >= 4) s_step = 0; }

    hal_motor_set_all(mtr[0], mtr[1], mtr[2], mtr[3]);
}

static void tof_test_tick(void) {
    gcs_send_tof(vert_estimator_tof_raw_cm(),
                 vert_estimator_velocity(),
                 vert_estimator_position(),
                 vert_estimator_f_z_g());
}

static void att_test_tick(void) {
    imu_data_t imu = hal_imu_read();
    if (!imu.ok) return;
    attitude_t *att = attitude_get();
    gcs_send_att(att->roll, att->pitch, att->yaw,
                 imu.accel_x, imu.accel_y, imu.accel_z,
                 imu.gyro_x,  imu.gyro_y,  imu.gyro_z);
}

/* ── 速度环梯形波: 匀加速→匀速→匀减速→反向匀速→循环 ── */
static void spd_trap_tick(void) {
    /* dt = 0.02s (task_aux 50Hz), dv = ACCEL * dt */
    float dv = SPD_TRAP_ACCEL * 0.02f;

    switch (s_trap_phase) {
    case TRAP_RAMP_UP:
        s_trap_spd += dv;
        if (s_trap_spd >= SPD_TRAP_VMAX) {
            s_trap_spd = SPD_TRAP_VMAX;
            s_trap_phase = TRAP_CRUISE_FWD;
            s_trap_timer = 0;
        }
        break;
    case TRAP_CRUISE_FWD:
        s_trap_timer++;
        if (s_trap_timer >= (SPD_TRAP_CRUISE_MS / 20)) {
            s_trap_phase = TRAP_RAMP_DOWN;
        }
        break;
    case TRAP_RAMP_DOWN:
        s_trap_spd -= dv;
        if (s_trap_spd <= -SPD_TRAP_VMAX) {
            s_trap_spd = -SPD_TRAP_VMAX;
            s_trap_phase = TRAP_CRUISE_REV;
            s_trap_timer = 0;
        }
        break;
    case TRAP_CRUISE_REV:
        s_trap_timer++;
        if (s_trap_timer >= (SPD_TRAP_CRUISE_MS / 20)) {
            s_trap_phase = TRAP_RAMP_UP;
        }
        break;
    }

    /* 注入速度参考 */
    if (SPD_TRAP_AXIS == 0) {
        bal_set_spd(s_trap_spd, 0.0f);
    } else {
        bal_set_spd(0.0f, s_trap_spd);
    }
}

bool  test_is_spd_step(void) { return s_type == TEST_SPD_STEP; }
float test_ab_fwd(void)     { return (SPD_TRAP_AXIS == 0) ? s_trap_spd : 0.0f; }
float test_ab_left(void)    { return (SPD_TRAP_AXIS == 1) ? s_trap_spd : 0.0f; }

void test_tick(void) {
    switch (s_type) {
    case TEST_MOTOR_SEQ: motor_tick(0); break;
    case TEST_MOTOR_ALL: motor_tick(1); break;
    case TEST_TOF:       tof_test_tick(); break;
    case TEST_ATT:       att_test_tick(); break;
    case TEST_SPD_STEP:   spd_trap_tick(); break;
    default: break;
    }
}
