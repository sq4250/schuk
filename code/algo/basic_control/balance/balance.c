#include "balance.h"
#include "pid.h"
#include "attitude.h"
#include "imu.h"

static vuint8 pitch_angle_vel_cnt = 0;
static vuint8 roll_angle_vel_cnt = 0;
static vuint8 pitch_angle_cnt = 0;
static vuint8 roll_angle_cnt = 0;

static void balance_control_pitch_angle_vel();
static void balance_control_pitch_angle();
static void balance_control_roll_angle_vel();
static void balance_control_roll_angle();

pid_controller_t pitch_angle_vel_pid;
pid_controller_t roll_angle_vel_pid;
pid_controller_t pitch_angle_pid;
pid_controller_t roll_angle_pid;

void balance_control_pitch_angle_vel_init(const pid_controller_t *data)
{
    pid_init_bystruct(&pitch_angle_vel_pid, data);
}

void balance_control_pitch_angle_init(const pid_controller_t *data)
{
    pid_init_bystruct(&pitch_angle_pid, data);
}

void balance_control_roll_angle_vel_init(const pid_controller_t *data)
{
    pid_init_bystruct(&roll_angle_vel_pid, data);
}

void balance_control_roll_angle_init(const pid_controller_t *data)
{
    pid_init_bystruct(&roll_angle_pid, data);
}

float balance_control_pitch()
{
    // 时间控制
    if (pitch_angle_vel_cnt % pitch_angle_vel_pid.time_delta == 0)
    {
        balance_control_pitch_angle_vel();
        pitch_angle_cnt = 0;
    }

    if (pitch_angle_cnt % pitch_angle_pid.time_delta == 0)
    {
        balance_control_pitch_angle();
        pitch_angle_vel_cnt = 0;
    }
    return pitch_angle_vel_pid.control_output;
}

float balance_control_roll()
{
    if (roll_angle_vel_cnt % roll_angle_vel_pid.time_delta == 0)
    {
        balance_control_roll_angle_vel();
        roll_angle_cnt = 0;
    }
    if (roll_angle_cnt % roll_angle_pid.time_delta == 0)
    {
        balance_control_roll_angle();
        roll_angle_vel_cnt = 0;
    }

    return roll_angle_vel_pid.control_output;
}

static void balance_control_pitch_angle_vel()
{
    // pitch 角速度环
    float pitch_gyro = imu_get_tmp_data().gyro_y;

    // 低通滤波器
    static float pitch_gyro_filtered = 0.0f;
    const float alpha = 0.5f; // 滤波系数 0~1
    pitch_gyro_filtered = alpha * pitch_gyro + (1 - alpha) * pitch_gyro_filtered;

    pitch_angle_vel_pid.expect = pitch_angle_pid.control_output; // 期望角速度由角度环输出
    pitch_angle_vel_pid.feedback = pitch_gyro_filtered;
    pid_position_controller(&pitch_angle_vel_pid);
    return;
}

static void balance_control_pitch_angle()
{
    pitch_angle_pid.expect = 0.0f; // 机械零点
    pitch_angle_pid.feedback = attitude_get_pitch();
    pid_position_controller(&pitch_angle_pid);

    // printf("%f, %f, %f\r\n", pitch_angle_pid.integrate, pitch_angle_pid.feedback, pitch_angle_pid.control_output);
    return;
}

static void balance_control_roll_angle_vel()
{
    float roll_gyro = imu_get_tmp_data().gyro_x;

    // 低通滤波器
    static float roll_gyro_filtered = 0.0f;
    const float alpha = 0.5f; // 滤波系数 0~1
    roll_gyro_filtered = alpha * roll_gyro + (1 - alpha) * roll_gyro_filtered;

    roll_angle_vel_pid.expect = roll_angle_pid.control_output; // 期望角速度由角度环输出
    roll_angle_vel_pid.feedback = roll_gyro_filtered;
    pid_position_controller(&roll_angle_vel_pid);
    return;
}

static void balance_control_roll_angle()
{
    roll_angle_pid.expect = 0.0f; // 机械零点
    roll_angle_pid.feedback = attitude_get_roll();

    pid_position_controller(&roll_angle_pid);
    printf("%f, %f, %f\r\n", roll_angle_pid.integrate, roll_angle_pid.feedback, roll_angle_pid.control_output);

    return;
}
