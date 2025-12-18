#include "turn.h"
#include "motor.h"
#include "imu.h"
#include "attitude.h"

static vuint8 turn_angle_vel_cnt = 0;
static vuint8 turn_angle_cnt = 0;

static void turn_control_angle_vel();
static void turn_control_angle();

pid_controller_t turn_angle_vel_pid;
pid_controller_t turn_angle_pid;

void turn_control_angle_vel_init(const pid_controller_t *data)
{
    pid_init_bystruct(&turn_angle_vel_pid, data);
}

void turn_control_angle_init(const pid_controller_t *data)
{
    pid_init_bystruct(&turn_angle_pid, data);
}

float turn_control()
{
    if (turn_angle_vel_cnt % turn_angle_vel_pid.time_delta == 0)
    {
        turn_control_angle_vel();
        turn_angle_vel_cnt = 0;
    }
    if (turn_angle_cnt % turn_angle_pid.time_delta == 0)
    {
        turn_control_angle();
        turn_angle_cnt = 0;
    }

    // 返回最内环输出
    return turn_angle_vel_pid.control_output;
}

static void turn_control_angle_vel()
{
    turn_angle_vel_pid.expect = turn_angle_pid.control_output; // 期望角速度由角度环输出
    turn_angle_vel_pid.feedback = imu_get_tmp_data().gyro_z;
    pid_position_controller(&turn_angle_vel_pid);
}

static void turn_control_angle()
{
    turn_angle_pid.expect = 0.0f; // 机械零点
    turn_angle_pid.feedback = attitude_get_yaw();
    pid_position_controller(&turn_angle_pid);
}