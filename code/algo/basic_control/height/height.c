#include "height.h"
#include "pid.h"
#include "stp23l.h"
#include "init.h"

static pid_controller_t height_pid;
static vuint8 height_control_cnt = 0;

static void height_controller();

void height_control_init(const pid_controller_t *data)
{
    pid_init_bystruct(&height_pid, data);
}

float height_control()
{
    if (height_control_cnt % height_pid.time_delta == 0)
    {
        height_controller();
        height_control_cnt = 0;
    }
    return height_pid.control_output;
}

static void height_controller()
{
    stp23l_frame_t frame;
    stp23l_pop_frame(&stp23l, &frame);

    height_pid.expect = 1000.0f; // 单位mm
    height_pid.feedback = (float)frame.points[11].distance;

    pid_position_controller(&height_pid);
    return;
}